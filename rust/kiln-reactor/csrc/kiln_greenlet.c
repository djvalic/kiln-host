// Stackful greenlets for kiln-reactor on glibc's ucontext: getcontext,
// makecontext and swapcontext. glibc saves the callee-saved registers,
// the FP registers the ABI keeps ($f20-$f30 as doubles on MIPS o32 FP64),
// the FCSR and the signal mask (one rt_sigprocmask per switch).
#include <stddef.h>
#include <ucontext.h>

size_t kiln_gl_ctx_size(void)
{
    return sizeof(ucontext_t);
}

size_t kiln_gl_ctx_align(void)
{
    return _Alignof(ucontext_t);
}

// A context that starts entry() on the stack [stack, stack + size)
int kiln_gl_make(void *ctx, void *stack, size_t size, void (*entry)(void))
{
    ucontext_t *uc = ctx;
    if (getcontext(uc) != 0)
        return -1;
    uc->uc_stack.ss_sp = stack;
    uc->uc_stack.ss_size = size;
    uc->uc_link = NULL;
    makecontext(uc, entry, 0);
    return 0;
}

// Save the running context in from, run to
int kiln_gl_swap(void *from, void *to)
{
    int r = swapcontext(from, to);
#if defined(KILN_GL_WRONG_FP) && defined(__mips__)
    // the selftest's wrong build: a switch that loses the callee-saved FP64
    // registers ($f20-$f30), as a swapcontext without the FP registers would
    // (no clobber list: the compiler must not save $f20 around it)
    __asm__ volatile (
        "mtc1 $zero, $f20\n\tmthc1 $zero, $f20\n\t"
        "mtc1 $zero, $f22\n\tmthc1 $zero, $f22\n\t"
        "mtc1 $zero, $f24\n\tmthc1 $zero, $f24\n\t"
        "mtc1 $zero, $f26\n\tmthc1 $zero, $f26\n\t"
        "mtc1 $zero, $f28\n\tmthc1 $zero, $f28\n\t"
        "mtc1 $zero, $f30\n\tmthc1 $zero, $f30");
#endif
    return r;
}
