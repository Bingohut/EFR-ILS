#ifndef EFR_ILS_DEBUG_HPP
#define EFR_ILS_DEBUG_HPP

#ifdef EFR_ILS_DEBUG_CHECKS
#include <cassert>
#define EFR_ILS_ASSERT(cond) assert(cond)
#else
#define EFR_ILS_ASSERT(cond) ((void)0)
#endif

#endif 
