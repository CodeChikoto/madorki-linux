# Madorki: an unmovable-page window for the Linux page allocator

Branch `madoki-6.12.41`, based on Linux 6.12.41 (tag `linux-6.12.41`).
This is a research prototype for a master's thesis. It is not meant for
production systems.

## The problem

Huge pages need physically contiguous free memory. Linux makes room by
migrating pages (compaction), but pages used by the kernel itself are
usually unmovable, and a 2 MiB pageblock that holds even one of them cannot
be emptied. Under memory shortage the allocator's fallback path places
unmovable pages in blocks of other types, so they spread across memory over
time.

## The approach

Madorki places new unmovable allocations in one contiguous range that grows
and shrinks on demand:

- **Mado (window).** A pageblock-aligned range in `ZONE_NORMAL` that
  unmovable and reclaimable requests prefer and movable requests normally
  avoid. When no free extent inside the window fits a request, the window
  adds the fewest whole pageblocks at its edge and migrates their movable
  pages out. It releases edge blocks that no longer hold unmovable pages,
  and it keeps no headroom.
- **Ki (tree).** The free extents inside the window are kept in a
  size-ordered red-black tree, so a best-fit lookup takes O(log n) time.
  Boundary tags let a free merge with its neighbours in O(1) time.
- **Side table.** One bit per page records which pages were allocated by
  non-movable requests. A block that holds such pages is still recognised
  after its migratetype label changes.

In paired 40-minute runs of two 5 GiB QEMU/KVM guests, differing only in
whether Madorki was on, 99.97 % of the unmovable pages in `ZONE_NORMAL` were
placed in the window. Mixed pageblocks fell by 77 % on average. Sixty
seconds after the load ended, the longest free run was about 1.1 GiB with
Madorki and 27 MiB without it. There was no measurable change in
CoreMark-PRO scores. The thesis gives the full method and results.

## Build and run

1. Build the kernel with `CONFIG_MADOKI=y` (on by default in this branch).
2. Turn the policy on, in one of three ways:
   - boot parameter `madoki_v54=early`: from the memblock hand-over, the
     earliest start;
   - boot parameter `madoki_v54=on`: a late start, after early boot;
   - at run time: `echo 1 > /sys/kernel/debug/madoki_v54/profile`.

   Without any of these, the window policy stays off. For a true upstream
   baseline, build `linux-6.12.41` itself.
3. Statistics, the verifier (`verify`), the window layout and the tunables
   are in `/sys/kernel/debug/madoki_v54/`.

The tests run the kernel in a disposable QEMU/KVM guest, so nothing is
installed on the host:

```sh
tools/testing/madoki/v54/run_vm.sh arch/x86/boot/bzImage out/ v54=on v54_test=t1
```

The header of `run_vm.sh` lists the environment it needs (QEMU and a
static busybox). `tools/testing/madoki/v54/guest_init.sh` lists the tests (`t1` to `t14`) and
their parameters. `tools/testing/madoki/pbcscan/` holds a page-level
pageblock scanner (`mm/pbcscan.c`) and its analysis scripts.

## Where the code is

| Path | Contents |
|---|---|
| `mm/madoki_v54.inc` | The current design: Mado, Ki, extension, early start, OOM verdict and self-tests (included from `mm/page_alloc.c`) |
| `mm/page_alloc.c`, `mm/internal.h` | Allocator hooks and the side table |
| `mm/pbcscan.c` | Read-only pageblock content scanner used for evaluation |
| `include/linux/immovable_window.h`, `mm/vmstat.c` | Earlier prototype phases and their counters |
| `tools/testing/madoki/` | VM test harness, stress programs and analysis scripts |

The earlier prototype phases are still in the tree, so `mm/page_alloc.c`
is much larger than upstream. The current design is the code in
`mm/madoki_v54.inc`.

## Names

The research is called **Madorki**. The code uses the shorter identifier
`madoki` in file names, symbols, branch names and boot parameters.

## Branches and versions

Branch names carry the Linux base version. Each base is marked by a tag:
for example, `linux-6.12.41` marks the base of this branch. A port to
another kernel version will go on its own branch, such as
`madoki-6.18.x`, with its own base tag.

`illuminator-reimplement-6.12.41` holds a separate reimplementation of
Illuminator (Panwar et al., ASPLOS 2018) on the same base.

## Related work

Madorki builds on ideas from:

- A. Panwar, A. Prasad, and K. Gopinath, "Making huge pages actually
  useful," ASPLOS, pp. 679-692, 2018 (Illuminator).
- K. Zhao et al., "Contiguitas: The pursuit of physical memory contiguity
  in datacenters," ISCA, 2023.

## License

This is a modified Linux kernel and is distributed under the same terms:
GPL-2.0 (with the Linux syscall note), as stated in `COPYING`. Each new
file carries an `SPDX-License-Identifier: GPL-2.0` line.
