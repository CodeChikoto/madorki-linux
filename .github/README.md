# Illuminator reimplemented on Linux 6.12.41

Branch `illuminator-reimplement-6.12.41`, based on Linux 6.12.41 (tag
`linux-6.12.41`).

This branch reimplements the ideas of **Illuminator**, from:

> A. Panwar, A. Prasad, and K. Gopinath, "Making huge pages actually
> useful," ASPLOS, pp. 679-692, 2018.

Illuminator was designed and evaluated by its authors on Linux 4.5.0. This
branch is an independent reimplementation of its ideas on Linux 6.12.41,
written for a master's thesis on physical memory fragmentation (see
`madoki-6.12.41`). It adds new ideas of its own, listed below. It is not the
authors' code, and its errors are not theirs. It is a research
prototype, not meant for production systems.

## The idea

A pageblock is *hybrid* (mixed) when it holds both movable and unmovable
allocations. Compaction cannot empty such a block, however many of its
movable pages it migrates. Illuminator therefore:

- identifies hybrid pageblocks;
- lets compaction skip them as migration sources, instead of spending
  migrations on blocks that can never become free;
- prefers hybrid pageblocks when an unmovable allocation must fall back to a
  block of another type, so unmovable pages collect in blocks that are
  already mixed instead of mixing clean ones.

## What this branch does

1. **Mixed-type block identification** (`mm/compaction.c`): a pageblock is
   hybrid if it contains both movable and unmovable allocated pages; free
   pages do not count. The upstream page_owner-based "Number of mixed
   blocks" report in `/proc/pagetypeinfo` is removed on this branch.
2. **Hybrid preference in fallback** (`mm/page_alloc.c`): when the
   allocator falls back to another migratetype, it prefers a free chunk in
   a hybrid pageblock.
3. **Side table (added in this reimplementation):** a per-zone table records
   for each pageblock whether it is hybrid and how many unmovable pages it
   holds. The allocation and free paths update it, and memory hotplug
   resizes it. Compaction and fallback ask the table first, so they do not
   scan the pageblock every time.

## Build

Build the kernel as usual; there is no separate configuration option. For
an upstream baseline, build `linux-6.12.41`.

## Branches and versions

Branch names carry the Linux base version. Each base is marked by a tag:
for example, `linux-6.12.41` marks the base of this branch. A port to
another kernel version will go on its own branch with its own base tag.

## License

This is a modified Linux kernel and is distributed under the same terms:
GPL-2.0 (with the Linux syscall note), as stated in `COPYING`.

The design ideas come from the paper cited above; please cite it when you
use or discuss Illuminator.
