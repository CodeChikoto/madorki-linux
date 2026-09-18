/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_MADOKI_CAUSAL_H
#define _LINUX_MADOKI_CAUSAL_H

#include <linux/compiler.h>
#include <linux/types.h>

struct vm_fault;

#ifdef CONFIG_MADOKI
extern bool madoki_causal_enabled;
unsigned int __madoki_causal_fault_enter(struct vm_fault *vmf);
void madoki_causal_payload_return(unsigned int token, unsigned long pfn,
				 unsigned int order, bool returned);
void madoki_causal_fault_exit(unsigned int token, unsigned long pfn,
			     unsigned int order, bool installed);

static inline unsigned int madoki_causal_fault_enter(struct vm_fault *vmf)
{
	if (unlikely(READ_ONCE(madoki_causal_enabled)))
		return __madoki_causal_fault_enter(vmf);
	return 0;
}
#else
static inline unsigned int madoki_causal_fault_enter(struct vm_fault *vmf)
{
	return 0;
}
static inline void madoki_causal_payload_return(unsigned int token,
		unsigned long pfn, unsigned int order, bool returned)
{
}
static inline void madoki_causal_fault_exit(unsigned int token,
		unsigned long pfn, unsigned int order, bool installed)
{
}
#endif
#endif
