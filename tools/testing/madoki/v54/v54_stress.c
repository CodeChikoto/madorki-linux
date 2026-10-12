// SPDX-License-Identifier: GPL-2.0
/*
 * Madoki #54 guest workload.  Runs as root inside a disposable VM.
 *
 *   v54_stress fill <pct>
 *	Touch NOHUGEPAGE anonymous memory until MemAvailable falls to <pct>%
 *	of its starting value, then hold it (movable pressure).  Prints
 *	"FILL mib=..." and stays alive until SIGTERM.
 *
 *   v54_stress churn <seconds> <pipe_mib> <pt_mib> <sock_pairs>
 *	Unmovable demand that is released at the end, in rounds:
 *	pipe buffers (order-0 GFP_KERNEL_ACCOUNT pages), page tables (one
 *	touched page per 2 MiB of a sparse mapping), and unix socket pairs
 *	with queued data (slab).  Prints "CHURN ..." lines; releases all
 *	of it before exiting so the window can shrink.
 *
 *   v54_stress pressure <pct> <seconds>
 *	Movable pressure that ramps MemAvailable down to <pct>% and churns
 *	(touch/release 64 MiB slices) for <seconds>; reports OOM survival.
 *
 *   v54_stress soak <seconds> <dev> <mnt> [unmov_pct] [floor_pct]
 *	Long mixed soak (movable slices, unmovable waves, block I/O, THP).
 *	unmov_pct: unmovable wave peak in % of MemTotal (default 15);
 *	floor_pct: movable floor in % of the starting MemAvailable (default 3).
 *	SIGUSR1 to the parent pauses every child (SIGSTOP), SIGUSR2 resumes
 *	them; the soak's end time is not extended.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define MIB	(1UL << 20)
#define PMD	(2UL << 20)

static volatile sig_atomic_t stop;
static volatile sig_atomic_t pause_req, resume_req;
static int soak_unmov_pct = 15, soak_floor_pct = 3;

static void on_usr(int sig)
{
	if (sig == SIGUSR1)
		pause_req = 1;
	else
		resume_req = 1;
}

static void on_term(int sig)
{
	(void)sig;
	stop = 1;
}

static double now_s(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static long mem_available_kib(void)
{
	char line[256];
	long v = -1;
	FILE *f = fopen("/proc/meminfo", "r");

	if (!f)
		return -1;
	while (fgets(line, sizeof(line), f))
		if (sscanf(line, "MemAvailable: %ld kB", &v) == 1)
			break;
	fclose(f);
	return v;
}

static void touch(char *p, size_t len)
{
	size_t off;

	for (off = 0; off < len; off += 4096)
		p[off] = 1;
}

static int fill(int pct)
{
	long start = mem_available_kib(), target = start / 100 * pct;
	size_t total = 0, step = 64 * MIB;

	signal(SIGTERM, on_term);
	while (!stop && mem_available_kib() > target) {
		char *p = mmap(NULL, step, PROT_READ | PROT_WRITE,
			       MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);

		if (p == MAP_FAILED)
			break;
		madvise(p, step, MADV_NOHUGEPAGE);
		touch(p, step);
		total += step;
	}
	printf("FILL mib=%zu avail_kib=%ld start_kib=%ld\n", total / MIB,
	       mem_available_kib(), start);
	fflush(stdout);
	while (!stop)
		pause();
	return 0;
}

static int churn(int seconds, int pipe_mib, int pt_mib, int sock_pairs)
{
	struct rlimit rl = { 65536, 65536 };
	int *pipes = calloc(2 * pipe_mib + 2, sizeof(int));
	int *socks = calloc(2 * sock_pairs + 2, sizeof(int));
	size_t pt_span = (size_t)pt_mib * MIB / 4096 * PMD;
	char *buf = malloc(MIB), *sparse;
	int npipes = 0, nsocks = 0, round;
	double t0 = now_s();
	size_t off;

	if (!pipes || !socks || !buf)
		return 2;
	setrlimit(RLIMIT_NOFILE, &rl);
	memset(buf, 0x5a, MIB);
	sparse = mmap(NULL, pt_span, PROT_READ | PROT_WRITE,
		      MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
	if (sparse == MAP_FAILED)
		return 2;
	madvise(sparse, pt_span, MADV_NOHUGEPAGE);

	/* Ramp up in rounds so demand arrives over time, not in one burst. */
	for (round = 0; round < 10; round++) {
		int want_pipes = pipe_mib * (round + 1) / 10;
		int want_socks = sock_pairs * (round + 1) / 10;
		size_t pt_end = pt_span / 10 * (round + 1);

		for (; npipes < want_pipes; npipes++) {
			int *fd = &pipes[2 * npipes];

			if (pipe(fd))
				break;
			fcntl(fd[1], F_SETPIPE_SZ, (int)MIB);
			if (write(fd[1], buf, MIB) != (ssize_t)MIB)
				break;
		}
		for (; nsocks < want_socks; nsocks++) {
			int *sv = &socks[2 * nsocks];

			if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv))
				break;
			fcntl(sv[1], F_SETFL, O_NONBLOCK);
			while (write(sv[1], buf, 65536) > 0)
				;
		}
		for (off = pt_span / 10 * round; off < pt_end; off += PMD)
			sparse[off] = 1;
		printf("CHURN round=%d pipes=%d socks=%d pt_mib=%zu t=%.1f avail_kib=%ld\n",
		       round, npipes, nsocks,
		       pt_end / PMD * 4096 / MIB, now_s() - t0,
		       mem_available_kib());
		fflush(stdout);
		usleep(seconds * 1000000 / 10);
	}

	/* Release in reverse so the window has whole free blocks to return. */
	while (npipes > 0) {
		npipes--;
		close(pipes[2 * npipes]);
		close(pipes[2 * npipes + 1]);
	}
	while (nsocks > 0) {
		nsocks--;
		close(socks[2 * nsocks]);
		close(socks[2 * nsocks + 1]);
	}
	munmap(sparse, pt_span);
	printf("CHURN released t=%.1f avail_kib=%ld\n", now_s() - t0,
	       mem_available_kib());
	fflush(stdout);
	return 0;
}

static int pressure(int pct, int seconds)
{
	long start = mem_available_kib(), target = start / 100 * (100 - pct);
	size_t slice = 64 * MIB, held = 0, cap = 1024;
	char **slices = calloc(cap, sizeof(char *));
	double t0 = now_s();
	unsigned long cycles = 0;
	int n = 0;

	if (!slices)
		return 2;
	/* ramp: hold slices until MemAvailable reaches the target */
	while (n < (int)cap && mem_available_kib() > target) {
		slices[n] = mmap(NULL, slice, PROT_READ | PROT_WRITE,
				 MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
		if (slices[n] == MAP_FAILED)
			break;
		madvise(slices[n], slice, MADV_NOHUGEPAGE);
		touch(slices[n], slice);
		held += slice;
		n++;
	}
	printf("PRESSURE ramp held_mib=%zu slices=%d avail_kib=%ld start_kib=%ld\n",
	       held / MIB, n, mem_available_kib(), start);
	fflush(stdout);
	/* churn: release and re-touch slices round-robin */
	while (n && now_s() - t0 < seconds) {
		int i = cycles % n;

		munmap(slices[i], slice);
		slices[i] = mmap(NULL, slice, PROT_READ | PROT_WRITE,
				 MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
		if (slices[i] == MAP_FAILED) {
			printf("PRESSURE mmap_failed cycle=%lu\n", cycles);
			return 3;
		}
		madvise(slices[i], slice, MADV_NOHUGEPAGE);
		touch(slices[i], slice);
		if (++cycles % 64 == 0) {
			printf("PRESSURE cycle=%lu t=%.1f avail_kib=%ld\n",
			       cycles, now_s() - t0, mem_available_kib());
			fflush(stdout);
		}
	}
	printf("PRESSURE done cycles=%lu t=%.1f\n", cycles, now_s() - t0);
	return 0;
}

/* Hold <mib> of MADV_HUGEPAGE anonymous memory (THP faults, khugepaged). */
static int thp(int mib)
{
	size_t len = (size_t)mib * MIB;
	char *p = mmap(NULL, len + PMD, PROT_READ | PROT_WRITE,
		       MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);

	if (p == MAP_FAILED)
		return 2;
	p = (char *)(((unsigned long)p + PMD - 1) & ~(PMD - 1));
	madvise(p, len, MADV_HUGEPAGE);
	touch(p, len);
	printf("THP held_mib=%d\n", mib);
	fflush(stdout);
	signal(SIGTERM, on_term);
	while (!stop)
		pause();
	return 0;
}

/*
 * soak <seconds> <dev> <mnt>: long very-high-pressure workload, four
 * children sharing progress counters; the parent prints one SOAK line
 * every 10 s and SOAK_STALL when no child made progress for 30 s.
 *   movable:   adaptive anon fill down to a floor of 3% of the starting
 *              MemAvailable, churning 16 MiB slices; backs off (releases
 *              slices) whenever MemAvailable drops below half the floor
 *   unmovable: 6-minute waves (3 min ramp, 1 min hold, 2 min release) of
 *              pipe buffers, page tables and unix-socket queues, peak
 *              ~15% of MemTotal
 *   bdev:      file create/write/fsync/read/delete on <mnt> plus buffered
 *              reads of the raw block device <dev> (bdev page cache is
 *              GFP_USER: LRU pages allocated as unmovable)
 *   thp:       re-fault a 128 MiB MADV_HUGEPAGE region every 30 s
 */
struct soak_progress {
	volatile unsigned long slices, held_mib, backoffs;
	volatile unsigned long unmov_mib, waves;
	volatile unsigned long fileops, rawreads_mib, io_errors;
	volatile unsigned long thp_faults;
};

static long mem_total_kib(void)
{
	char line[256];
	long v = -1;
	FILE *f = fopen("/proc/meminfo", "r");

	if (!f)
		return -1;
	while (fgets(line, sizeof(line), f))
		if (sscanf(line, "MemTotal: %ld kB", &v) == 1)
			break;
	fclose(f);
	return v;
}

static void soak_movable(struct soak_progress *pg, double end)
{
	size_t slice = 16 * MIB, cap = 4096;
	char **sl = calloc(cap, sizeof(char *));
	long floor_kib = mem_available_kib() * soak_floor_pct / 100;
	unsigned long n = 0, i = 0;

	while (now_s() < end) {
		long avail = mem_available_kib();

		if (avail < floor_kib / 2 && n) {
			munmap(sl[--n], slice);
			pg->backoffs++;
		} else if (avail > floor_kib && n < cap) {
			sl[n] = mmap(NULL, slice, PROT_READ | PROT_WRITE,
				     MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
			if (sl[n] != MAP_FAILED) {
				madvise(sl[n], slice, MADV_NOHUGEPAGE);
				touch(sl[n], slice);
				n++;
			}
		} else if (n) {
			/* churn: release and re-touch one slice */
			i = (i + 1) % n;
			munmap(sl[i], slice);
			sl[i] = mmap(NULL, slice, PROT_READ | PROT_WRITE,
				     MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
			if (sl[i] == MAP_FAILED) {
				sl[i] = sl[--n];
				continue;
			}
			madvise(sl[i], slice, MADV_NOHUGEPAGE);
			touch(sl[i], slice);
		}
		pg->slices++;
		pg->held_mib = n * slice / MIB;
	}
}

static void soak_unmovable(struct soak_progress *pg, double end)
{
	long peak_mib = mem_total_kib() / 1024 * soak_unmov_pct / 100;
	int pipe_mib = peak_mib * 70 / 100, pt_mib = peak_mib * 20 / 100;
	int socks = 128, npipes = 0, nsocks = 0;
	int *pipes = calloc(2 * pipe_mib + 2, sizeof(int));
	int *sv = calloc(2 * socks + 2, sizeof(int));
	size_t pt_span = (size_t)pt_mib * MIB / 4096 * PMD;
	char *buf = malloc(MIB), *sparse = NULL;
	struct rlimit rl = { 65536, 65536 };
	size_t pt_done = 0, off;

	setrlimit(RLIMIT_NOFILE, &rl);
	memset(buf, 0x5a, MIB);
	while (now_s() < end) {
		double w0 = now_s();
		int step;

		sparse = mmap(NULL, pt_span, PROT_READ | PROT_WRITE,
			      MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE,
			      -1, 0);
		if (sparse != MAP_FAILED)
			madvise(sparse, pt_span, MADV_NOHUGEPAGE);
		pt_done = 0;
		/* ramp over 180 s in 18 steps */
		for (step = 1; step <= 18 && now_s() < end; step++) {
			int want_p = pipe_mib * step / 18;
			int want_s = socks * step / 18;
			size_t want_pt = pt_span / 18 * step;

			for (; npipes < want_p; npipes++) {
				int *fd = &pipes[2 * npipes];

				if (pipe(fd))
					break;
				fcntl(fd[1], F_SETPIPE_SZ, (int)MIB);
				if (write(fd[1], buf, MIB) != (ssize_t)MIB) {
					npipes++;
					break;
				}
			}
			for (; nsocks < want_s; nsocks++) {
				int *s = &sv[2 * nsocks];

				if (socketpair(AF_UNIX, SOCK_STREAM, 0, s))
					break;
				fcntl(s[1], F_SETFL, O_NONBLOCK);
				while (write(s[1], buf, 65536) > 0)
					;
			}
			if (sparse != MAP_FAILED)
				for (off = pt_done; off < want_pt; off += PMD)
					sparse[off] = 1;
			pt_done = want_pt;
			pg->unmov_mib = npipes + pt_done / PMD * 4096 / MIB +
					nsocks / 4;
			sleep(10);
		}
		/* hold 60 s */
		while (now_s() < w0 + 240 && now_s() < end)
			sleep(5);
		/* release over 120 s: newest first, in 12 steps */
		for (step = 1; step <= 12; step++) {
			int keep_p = pipe_mib * (12 - step) / 12;
			int keep_s = socks * (12 - step) / 12;

			while (npipes > keep_p) {
				npipes--;
				close(pipes[2 * npipes]);
				close(pipes[2 * npipes + 1]);
			}
			while (nsocks > keep_s) {
				nsocks--;
				close(sv[2 * nsocks]);
				close(sv[2 * nsocks + 1]);
			}
			if (step == 12 && sparse != MAP_FAILED) {
				munmap(sparse, pt_span);
				sparse = MAP_FAILED;
			}
			pg->unmov_mib = npipes + nsocks / 4 +
				(sparse != MAP_FAILED ? pt_done / PMD * 4096 / MIB : 0);
			if (now_s() >= end)
				continue;
			sleep(10);
		}
		pg->waves++;
	}
}

static void soak_bdev(struct soak_progress *pg, double end, const char *dev,
		      const char *mnt)
{
	char path[256], *buf = malloc(4 * MIB);
	double last_raw = 0;
	unsigned long k = 0;
	int raw;

	memset(buf, 0xa5, 4 * MIB);
	raw = open(dev, O_RDONLY);
	while (now_s() < end) {
		int fd;

		snprintf(path, sizeof(path), "%s/f%lu", mnt, k % 24);
		fd = open(path, O_CREAT | O_TRUNC | O_WRONLY, 0644);
		if (fd < 0 || write(fd, buf, 4 * MIB) != (ssize_t)(4 * MIB) ||
		    fsync(fd))
			pg->io_errors++;
		if (fd >= 0)
			close(fd);
		snprintf(path, sizeof(path), "%s/f%lu", mnt, (k + 12) % 24);
		fd = open(path, O_RDONLY);
		if (fd >= 0) {
			while (read(fd, buf, 4 * MIB) > 0)
				;
			close(fd);
		}
		if (k % 6 == 5) {
			snprintf(path, sizeof(path), "%s/f%lu", mnt, (k + 3) % 24);
			unlink(path);
		}
		k++;
		pg->fileops++;
		/* buffered read of the raw device every 20 s: bdev page cache */
		if (raw >= 0 && now_s() - last_raw > 20) {
			long got = 0;

			lseek(raw, 0, SEEK_SET);
			while (got < 64 * (long)MIB) {
				ssize_t r = read(raw, buf, 4 * MIB);

				if (r <= 0)
					break;
				got += r;
			}
			pg->rawreads_mib += got / MIB;
			last_raw = now_s();
		}
		usleep(50000);
	}
}

static void soak_thp(struct soak_progress *pg, double end)
{
	size_t len = 128 * MIB;

	while (now_s() < end) {
		char *p = mmap(NULL, len + PMD, PROT_READ | PROT_WRITE,
			       MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);

		if (p != MAP_FAILED) {
			char *a = (char *)(((unsigned long)p + PMD - 1) & ~(PMD - 1));

			madvise(a, len, MADV_HUGEPAGE);
			touch(a, len);
			pg->thp_faults++;
			sleep(30);
			munmap(p, len + PMD);
		} else {
			sleep(30);
		}
	}
}

static int soak(int seconds, const char *dev, const char *mnt)
{
	struct soak_progress *pg = mmap(NULL, sizeof(*pg), PROT_READ | PROT_WRITE,
					MAP_SHARED | MAP_ANONYMOUS, -1, 0);
	double t0 = now_s(), end = t0 + seconds, last_change = t0;
	unsigned long last_sum = 0;
	pid_t kids[4];
	int i, status, rc = 0;

	if (pg == MAP_FAILED)
		return 2;
	memset((void *)pg, 0, sizeof(*pg));
	signal(SIGUSR1, on_usr);
	signal(SIGUSR2, on_usr);
	for (i = 0; i < 4; i++) {
		kids[i] = fork();
		if (kids[i] == 0) {
			signal(SIGUSR1, SIG_DFL);
			signal(SIGUSR2, SIG_DFL);
			if (i == 0)
				soak_movable(pg, end);
			else if (i == 1)
				soak_unmovable(pg, end);
			else if (i == 2)
				soak_bdev(pg, end, dev, mnt);
			else
				soak_thp(pg, end);
			_exit(0);
		}
	}
	while (now_s() < end + 5) {
		unsigned long sum = pg->slices + pg->fileops + pg->thp_faults +
				    pg->waves + pg->unmov_mib;
		double t = now_s();

		if (pause_req) {
			pause_req = 0;
			for (i = 0; i < 4; i++)
				kill(kids[i], SIGSTOP);
			printf("SOAK paused t=%.0f\n", t - t0);
			while (!resume_req)
				usleep(100000);
		}
		if (resume_req) {
			resume_req = 0;
			for (i = 0; i < 4; i++)
				kill(kids[i], SIGCONT);
			last_change = t = now_s();
			printf("SOAK resumed t=%.0f\n", t - t0);
		}
		sleep(10);
		printf("SOAK t=%.0f avail_kib=%ld slices=%lu held_mib=%lu backoffs=%lu unmov_mib=%lu waves=%lu fileops=%lu rawreads_mib=%lu io_errors=%lu thp_faults=%lu\n",
		       now_s() - t0, mem_available_kib(), pg->slices,
		       pg->held_mib, pg->backoffs, pg->unmov_mib, pg->waves,
		       pg->fileops, pg->rawreads_mib, pg->io_errors,
		       pg->thp_faults);
		if (sum != last_sum) {
			last_sum = sum;
			last_change = t;
		} else if (t - last_change > 30 && t < end) {
			printf("SOAK_STALL t=%.0f since=%.0f\n", t - t0,
			       t - last_change);
		}
	}
	for (i = 0; i < 4; i++) {
		if (waitpid(kids[i], &status, 0) < 0 ||
		    !WIFEXITED(status) || WEXITSTATUS(status))
			rc = 3;
		printf("SOAK child=%d %s=%d\n", i,
		       WIFSIGNALED(status) ? "signal" : "exit",
		       WIFSIGNALED(status) ? WTERMSIG(status) :
		       WEXITSTATUS(status));
	}
	printf("SOAK done rc=%d\n", rc);
	return rc;
}

int main(int argc, char **argv)
{
	setvbuf(stdout, NULL, _IOLBF, 0);
	if (argc >= 3 && !strcmp(argv[1], "fill"))
		return fill(atoi(argv[2]));
	if (argc >= 6 && !strcmp(argv[1], "churn"))
		return churn(atoi(argv[2]), atoi(argv[3]), atoi(argv[4]),
			     atoi(argv[5]));
	if (argc >= 4 && !strcmp(argv[1], "pressure"))
		return pressure(atoi(argv[2]), atoi(argv[3]));
	if (argc >= 3 && !strcmp(argv[1], "thp"))
		return thp(atoi(argv[2]));
	if (argc >= 5 && !strcmp(argv[1], "soak")) {
		if (argc >= 6)
			soak_unmov_pct = atoi(argv[5]);
		if (argc >= 7)
			soak_floor_pct = atoi(argv[6]);
		return soak(atoi(argv[2]), argv[3], argv[4]);
	}
	fprintf(stderr, "usage: v54_stress fill <pct> | churn <s> <pipe_mib> <pt_mib> <socks> | pressure <pct> <s>\n");
	return 1;
}
