// SPDX-License-Identifier: GPL-2.0
/*
 * Madoki regression: emergency THP handoff classification and allocator
 * forward progress (GOAL52, #51 post-THP strict 0->3).
 *
 * Runs inside a disposable VM as root with the GOAL51 ON controls active.
 * It holds NOHUGEPAGE anonymous memory in steps until MemAvailable falls
 * to a floor, and after every step faults THP-sized regions:
 *
 *   light:  MADV_HUGEPAGE with defrag=never, the GOAL51 THP profile
 *           (enabled=madvise, defrag=never).  The fault uses
 *           GFP_TRANSHUGE_LIGHT without reclaim bits, so Madoki treats it
 *           as emergency and may take the explicit bypass.
 *   direct: MADV_HUGEPAGE with defrag=always.  The fault uses
 *           GFP_TRANSHUGE with direct reclaim, so the request is NOT
 *           emergency; an inside handoff there is a real breach.
 *
 * For each THP-sized fault it reports whether a THP was mapped and whether
 * its PFN lies inside the current window.  The verdict is computed on the
 * host from kernel counters captured around each phase; this program only
 * produces the workload and per-fault observations.
 *
 * Every step prints a progress line, so a stall is visible as the last
 * line before the host-side deadline.
 *
 * "shape" mode runs before the window is activated.  A fresh small VM has
 * almost no hybrid pageblocks, so the hybrid-span window is a single block
 * and nothing can land inside it.  shape reproduces the layout of a
 * long-running host (see shape() for the steps): UNMOVABLE-labelled blocks
 * with spread hybrid blocks around them and some wholly free UNMOVABLE
 * blocks inside the span.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#define MIB		(1UL << 20)
#define THP_SIZE	(2 * MIB)
#define KPF_THP		22

static unsigned long zone_start_pfn;
static long win_left = -1, win_right = -1;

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

static void read_normal_start_pfn(void)
{
	char line[256];
	int in_normal = 0;
	FILE *f = fopen("/proc/zoneinfo", "r");

	if (!f)
		return;
	while (fgets(line, sizeof(line), f)) {
		if (strncmp(line, "Node ", 5) == 0)
			in_normal = strstr(line, "zone   Normal") != NULL;
		if (in_normal && sscanf(line, " start_pfn: %lu",
					&zone_start_pfn) == 1)
			break;
	}
	fclose(f);
}

/* Window bounds as reported by the anchor line of the Madoki state file. */
static void read_window(void)
{
	char line[4096];
	FILE *f = fopen("/sys/kernel/debug/madoki/state", "r");

	win_left = win_right = -1;
	if (!f)
		return;
	while (fgets(line, sizeof(line), f)) {
		char *p = strstr(line, "window_pb=[");

		if (p && strstr(line, "anchor_73v")) {
			sscanf(p, "window_pb=[%ld,%ld]", &win_left, &win_right);
			break;
		}
	}
	fclose(f);
}

static int vaddr_pfn(int pm_fd, void *addr, uint64_t *pfn)
{
	uint64_t ent;
	off_t off = ((uintptr_t)addr / sysconf(_SC_PAGESIZE)) * sizeof(ent);

	if (pread(pm_fd, &ent, sizeof(ent), off) != sizeof(ent))
		return -1;
	if (!(ent & (1ULL << 63)))
		return -1;
	*pfn = ent & ((1ULL << 55) - 1);
	return 0;
}

static int pfn_is_thp(int kpf_fd, uint64_t pfn)
{
	uint64_t flags;

	if (pread(kpf_fd, &flags, sizeof(flags), pfn * sizeof(flags)) !=
	    sizeof(flags))
		return -1;
	return !!(flags & (1ULL << KPF_THP));
}

static void *map_aligned(size_t size)
{
	size_t len = size + THP_SIZE;
	char *p = mmap(NULL, len, PROT_READ | PROT_WRITE,
		       MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	uintptr_t a;

	if (p == MAP_FAILED)
		return NULL;
	a = ((uintptr_t)p + THP_SIZE - 1) & ~(THP_SIZE - 1);
	return (void *)a;
}

static int set_defrag(const char *mode)
{
	int fd = open("/sys/kernel/mm/transparent_hugepage/defrag", O_WRONLY);
	int ok;

	if (fd < 0)
		return -1;
	ok = write(fd, mode, strlen(mode)) == (ssize_t)strlen(mode);
	close(fd);
	return ok ? 0 : -1;
}

static void thp_probe(const char *kind, const char *defrag, int count,
		      int step, int pm_fd, int kpf_fd)
{
	int i;

	if (set_defrag(defrag))
		printf("DEFRAG set=%s failed errno=%d\n", defrag, errno);
	read_window();
	for (i = 0; i < count; i++) {
		char *r = map_aligned(THP_SIZE);
		uint64_t pfn = 0;
		long pb = -1;
		int thp = -1, inside = 0;
		double t0;

		if (!r) {
			printf("THP kind=%s step=%d i=%d mmap_errno=%d\n",
			       kind, step, i, errno);
			continue;
		}
		madvise(r, THP_SIZE, MADV_HUGEPAGE);
		t0 = now_s();
		r[0] = 1;	/* the fault under test */
		if (vaddr_pfn(pm_fd, r, &pfn) == 0) {
			thp = pfn_is_thp(kpf_fd, pfn);
			if (pfn >= zone_start_pfn) {
				pb = (long)((pfn - zone_start_pfn) >> 9);
				inside = win_left >= 0 && pb >= win_left &&
					 pb <= win_right;
			}
		}
		printf("THP kind=%s step=%d i=%d pfn=%" PRIu64
		       " pb=%ld thp=%d inside=%d win=[%ld,%ld] fault_ms=%.3f\n",
		       kind, step, i, pfn, pb, thp, inside, win_left,
		       win_right, (now_s() - t0) * 1e3);
		/* keep the mapping: the THP stays allocated for the run */
	}
	fflush(stdout);
}

static int open_pipes(int *fds, int n, const char *buf)
{
	int i;

	for (i = 0; i < n; i++) {
		if (pipe(&fds[2 * i]))
			break;
		fcntl(fds[2 * i + 1], F_SETPIPE_SZ, (int)MIB);
		if (write(fds[2 * i + 1], buf, MIB) != (ssize_t)MIB) {
			i++;
			break;
		}
	}
	return i;
}

/*
 * Order matters:
 *  1. pre pipes while memory is free: unmovable fallback claims whole
 *     blocks, giving UNMOVABLE-labelled blocks (the bulk of #51's window);
 *  2. near-full movable fill with sparse holes;
 *  3. post pipes: the unmovable lists are exhausted, so order-0 requests
 *     steal single pages from sparse holes without claiming the block;
 *     the block stays MOVABLE and the side table marks it hybrid.  These
 *     spread hybrids define the window span at activation;
 *  4. close alternating groups of pre pipes: some UNMOVABLE blocks become
 *     entirely free order-9 candidates for a later claim fallback;
 *  5. release the fill.  A forked holder keeps the remaining pipes.
 */
static int shape(int fill_pct, int pre_mib, int group, int stride,
		 int post_mib)
{
	struct rlimit rl = { 65536, 65536 };
	int *pre, *post, i, npre, npost, kept = 0, closed = 0;
	size_t fill_len, off;
	char *fill, *buf;
	long avail;
	pid_t pid;

	setrlimit(RLIMIT_NOFILE, &rl);
	pre = calloc(pre_mib * 2 + 2, sizeof(int));
	post = calloc(post_mib * 2 + 2, sizeof(int));
	buf = malloc(MIB);
	if (!pre || !post || !buf)
		return 2;
	memset(buf, 0x5a, MIB);

	npre = open_pipes(pre, pre_mib, buf);
	printf("SHAPE pre_pipes=%d avail_kib=%ld\n", npre, mem_available_kib());

	avail = mem_available_kib();
	fill_len = (size_t)(avail > 0 ? avail : 0) * 1024 / 100 * fill_pct;
	fill_len &= ~(THP_SIZE - 1);
	fill = map_aligned(fill_len);
	if (!fill)
		return 2;
	madvise(fill, fill_len, MADV_NOHUGEPAGE);
	for (off = 0; off < fill_len; off += 4096)
		fill[off] = 1;
	for (off = 0; off < fill_len; off += (size_t)stride * 4096)
		madvise(fill + off, 4096, MADV_DONTNEED);
	printf("SHAPE fill_mib=%zu hole_stride=%d avail_kib=%ld\n",
	       fill_len / MIB, stride, mem_available_kib());

	npost = open_pipes(post, post_mib, buf);
	printf("SHAPE post_pipes=%d avail_kib=%ld\n", npost,
	       mem_available_kib());

	for (i = 0; i < npre; i++) {
		if ((i / group) % 2) {
			close(pre[2 * i]);
			close(pre[2 * i + 1]);
			closed++;
		} else {
			kept++;
		}
	}
	munmap(fill, fill_len);
	printf("SHAPE released_fill pre_kept=%d pre_closed=%d group=%d "
	       "avail_kib=%ld\n", kept, closed, group, mem_available_kib());

	pid = fork();
	if (pid < 0)
		return 2;
	if (pid > 0) {
		printf("SHAPE holder_pid=%d\n", pid);
		return 0;
	}
	for (;;)
		pause();
}

static int probe(long floor_kib, int step_mib, int probes, int max_steps)
{
	int pm_fd, kpf_fd, step;
	double t_start = now_s();

	pm_fd = open("/proc/self/pagemap", O_RDONLY);
	kpf_fd = open("/proc/kpageflags", O_RDONLY);
	if (pm_fd < 0 || kpf_fd < 0) {
		perror("open pagemap/kpageflags");
		return 2;
	}
	read_normal_start_pfn();
	printf("START floor_kib=%ld step_mib=%d probes=%d max_steps=%d "
	       "normal_start_pfn=%lu\n", floor_kib, step_mib, probes,
	       max_steps, zone_start_pfn);

	for (step = 0; step < max_steps; step++) {
		long avail = mem_available_kib();
		size_t len = (size_t)step_mib * MIB;
		char *fill;
		size_t off;
		double t0;

		printf("STEP %d t=%.3f avail_kib=%ld\n", step,
		       now_s() - t_start, avail);
		if (avail >= 0 && avail < floor_kib)
			break;

		fill = map_aligned(len);
		if (!fill) {
			printf("FILL step=%d mmap_errno=%d\n", step, errno);
			break;
		}
		madvise(fill, len, MADV_NOHUGEPAGE);
		t0 = now_s();
		for (off = 0; off < len; off += 4096)
			fill[off] = 1;
		printf("FILL step=%d mib=%d touch_ms=%.3f\n", step, step_mib,
		       (now_s() - t0) * 1e3);

		thp_probe("light", "never", probes, step, pm_fd, kpf_fd);
	}

	/* Non-emergency control under the same low-memory state. */
	thp_probe("direct", "always", probes * 2, step, pm_fd, kpf_fd);
	set_defrag("never");

	/* Plain 4 KiB movable forward progress at the floor. */
	{
		size_t len = 16 * MIB, off;
		char *p = map_aligned(len);
		double t0 = now_s();

		if (p) {
			madvise(p, len, MADV_NOHUGEPAGE);
			for (off = 0; off < len; off += 4096)
				p[off] = 1;
		}
		printf("SMALL mib=16 ok=%d touch_ms=%.3f\n", p != NULL,
		       (now_s() - t0) * 1e3);
	}

	printf("DONE steps=%d elapsed_s=%.3f avail_kib=%ld\n", step,
	       now_s() - t_start, mem_available_kib());
	return 0;
}

int main(int argc, char **argv)
{
	setvbuf(stdout, NULL, _IOLBF, 0);
	if (argc > 1 && strcmp(argv[1], "shape") == 0)
		return shape(argc > 2 ? atoi(argv[2]) : 95,
			     argc > 3 ? atoi(argv[3]) : 512,
			     argc > 4 ? atoi(argv[4]) : 4,
			     argc > 5 ? atoi(argv[5]) : 8,
			     argc > 6 ? atoi(argv[6]) : 64);
	return probe(argc > 1 ? atol(argv[1]) : 131072,
		     argc > 2 ? atoi(argv[2]) : 32,
		     argc > 3 ? atoi(argv[3]) : 8,
		     argc > 4 ? atoi(argv[4]) : 400);
}
