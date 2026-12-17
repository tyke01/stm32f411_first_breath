#ifndef CYCLE_COUNTER_HPP
#define CYCLE_COUNTER_HPP

#include "main.h"
#include <cstdint>

inline void cycleCounterInit() {
  CoreDebug->DEMCR |=
      CoreDebug_DEMCR_TRCENA_Msk;      // enable the debug/trace block
  DWT->CYCCNT = 0;                     // reset the count
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk; // start counting
}

#endif /* CYCLE_COUNTER_HPP */