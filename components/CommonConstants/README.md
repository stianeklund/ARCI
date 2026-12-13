# CommonConstants

Header-only FreeRTOS locking helpers shared across components.

## Key Contents

- **rtos_mutex.h**: RAII wrappers around FreeRTOS mutexes
  - `RtosMutex`: non-recursive mutex with priority inheritance
  - `RtosRecursiveMutex`: recursive mutex
  - `RtosLockGuard`: scoped lock (like `std::lock_guard`)
  - `RtosUniqueLock`: deferred/try locking (like `std::unique_lock`)

## Usage

```cpp
#include "rtos_mutex.h"

RtosMutex mutex;
{
    RtosLockGuard lock(mutex);
    // critical section
}
```

## Dependencies

None beyond FreeRTOS and log (ESP-IDF common requirements).

## Build

```cmake
idf_component_register(INCLUDE_DIRS "include")
```
