/*
 * Minimal CMSIS compiler/intrinsic bridge for ARM Cortex-M3 (STM32F103) and native host C11 builds.
 * Avoids conflicts with legacy STM32F10x StdPeriph CMSIS CoreSupport v1.30 (core_cm3.h).
 */
#ifndef CMSIS_COMPILER_H
#define CMSIS_COMPILER_H

#include <stdint.h>

#ifndef __ASM
  #define __ASM               __asm
#endif
#ifndef __INLINE
  #define __INLINE            inline
#endif
#ifndef __STATIC_INLINE
  #define __STATIC_INLINE     static inline
#endif
#ifndef __STATIC_FORCEINLINE
  #define __STATIC_FORCEINLINE __attribute__((always_inline)) static inline
#endif
#ifndef __WEAK
  #define __WEAK              __attribute__((weak))
#endif
#ifndef __ALIGNED
  #define __ALIGNED(x)        __attribute__((aligned(x)))
#endif
#ifndef __PACKED_STRUCT
  #define __PACKED_STRUCT     struct __attribute__((packed, aligned(1)))
#endif

#if defined(__arm__) && (defined(__ARM_ARCH_7M__) || defined(__ARM_ARCH_7EM__))
  /* Native 1-cycle hardware SSAT instruction on ARM Cortex-M3/M4/M7 */
  #ifndef __SSAT
    #define __SSAT(ARG1, ARG2) \
    __extension__ \
    ({ \
      int32_t __RES, __ARG1 = (ARG1); \
      __ASM volatile ("ssat %0, %1, %2" : "=r" (__RES) : "I" (ARG2), "r" (__ARG1) : "cc"); \
      __RES; \
    })
  #endif
#else
  /* Portable UB-free C11 fallback for native host CI (x86_64/ARM64 ASan+UBSan) */
  __STATIC_FORCEINLINE int32_t __SSAT(int32_t val, uint32_t sat)
  {
    if ((sat >= 1U) && (sat <= 32U)) {
      const int32_t max = (int32_t)((1UL << (sat - 1U)) - 1UL);
      const int32_t min = -1 - max;
      if (val > max) {
        return max;
      }
      if (val < min) {
        return min;
      }
    }
    return val;
  }
#endif

#ifndef __CLZ
  #if defined(__GNUC__)
    __STATIC_FORCEINLINE uint8_t __CLZ(uint32_t data)
    {
      return (data == 0U) ? 32U : (uint8_t)__builtin_clz(data);
    }
  #else
    __STATIC_FORCEINLINE uint8_t __CLZ(uint32_t data)
    {
      if (data == 0U) { return 32U; }
      uint8_t count = 0U;
      while ((data & 0x80000000U) == 0U) {
        count++;
        data <<= 1U;
      }
      return count;
    }
  #endif
#endif

#endif /* CMSIS_COMPILER_H */
