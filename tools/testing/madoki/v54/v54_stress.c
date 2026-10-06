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
#include <time.h>
#include <unistd.h>

#define MIB	(1UL << 20)
#define PMD	(2UL << 20)

static volatile sig_atomic_t stop;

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
	fprintf(stderr, "usage: v54_stress fill <pct> | churn <s> <pipe_mib> <pt_mib> <socks> | pressure <pct> <s>\n");
	return 1;
}
