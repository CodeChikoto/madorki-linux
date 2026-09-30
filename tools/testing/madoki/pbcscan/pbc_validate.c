// SPDX-License-Identifier: GPL-2.0
/*
 * pbcscan validation workload: creates known page populations one step at
 * a time and, after each step, dumps /sys/kernel/debug/pbcscan/blocks and
 * /proc/meminfo to stdout between markers so the host can compare the
 * scanner's per-class deltas with the expected sizes and with meminfo.
 *
 *   step anon    256 MiB anonymous, NOHUGEPAGE, touched  -> lru_anon
 *   step pipes   64 MiB of pipe buffers                  -> kernel_other
 *   step ptables one touched page per 2 MiB over 16 GiB  -> pgtable (+8192)
 *   step files   40000 empty files in /tmp               -> slab_recl
 *   step release everything above released               -> back to base
 * Two back-to-back idle scans at the start measure scan-to-scan noise.
 */
#define _GNU_SOURCE
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <unistd.h>

#define MIB (1UL << 20)

static void dump(const char *name, const char *path)
{
	char buf[65536];
	ssize_t n;
	int fd = open(path, O_RDONLY);

	printf("=== BEGIN %s\n", name);
	fflush(stdout);
	if (fd >= 0) {
		while ((n = read(fd, buf, sizeof(buf))) > 0)
			fwrite(buf, 1, n, stdout);
		close(fd);
	}
	printf("=== END\n");
	fflush(stdout);
}

static void scan(const char *step)
{
	char name[64];

	snprintf(name, sizeof(name), "scan.%s", step);
	dump(name, "/sys/kernel/debug/pbcscan/blocks");
	snprintf(name, sizeof(name), "meminfo.%s", step);
	dump(name, "/proc/meminfo");
}

int main(void)
{
	struct rlimit rl = { 65536, 65536 };
	size_t anon_len = 256 * MIB, pt_span = 16UL << 30, off;
	int pipes = 64, fds[128], i;
	char *anon, *pt, *buf, path[64];

	setvbuf(stdout, NULL, _IOLBF, 0);
	setrlimit(RLIMIT_NOFILE, &rl);
	buf = malloc(MIB);
	memset(buf, 0x5a, MIB);

	scan("idle0");
	scan("idle1");

	anon = mmap(NULL, anon_len, PROT_READ | PROT_WRITE,
		    MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	madvise(anon, anon_len, MADV_NOHUGEPAGE);
	for (off = 0; off < anon_len; off += 4096)
		anon[off] = 1;
	scan("anon");

	for (i = 0; i < pipes; i++) {
		pipe(&fds[2 * i]);
		fcntl(fds[2 * i + 1], F_SETPIPE_SZ, (int)MIB);
		write(fds[2 * i + 1], buf, MIB);
	}
	scan("pipes");

	pt = mmap(NULL, pt_span, PROT_READ | PROT_WRITE,
		  MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
	madvise(pt, pt_span, MADV_NOHUGEPAGE);
	for (off = 0; off < pt_span; off += 2 * MIB)
		pt[off] = 1;
	scan("ptables");

	for (i = 0; i < 40000; i++) {
		int fd;

		snprintf(path, sizeof(path), "/tmp/f%d", i);
		fd = open(path, O_CREAT | O_WRONLY, 0600);
		if (fd >= 0)
			close(fd);
	}
	scan("files");

	munmap(anon, anon_len);
	munmap(pt, pt_span);
	for (i = 0; i < 2 * pipes; i++)
		close(fds[i]);
	for (i = 0; i < 40000; i++) {
		snprintf(path, sizeof(path), "/tmp/f%d", i);
		unlink(path);
	}
	scan("release");
	printf("VALIDATE_DONE\n");
	return 0;
}
