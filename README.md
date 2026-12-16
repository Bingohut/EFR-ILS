# EFR-ILS

EFR-ILS is a two-stage C++17 solver for the vehicle routing problem with simultaneous pickup and delivery and time windows (VRPSPDTW).

## Build and test

Requires CMake 3.18+. On Windows with MinGW, add `-G "MinGW Makefiles"` to the first command.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
cmake -E chdir build ctest --output-on-failure
```

## Benchmark instances

Both datasets are available in the [VRPenstein benchmark archive](https://raw.githubusercontent.com/senshineL/VRPenstein/c912c57aa387d31c20c036f11d0bca3c69ce93da/data/data.tar.gz) provided by the MATE authors.

| Benchmark | Instances used | Customers per instance | Files |
| --- | ---: | ---: | --- |
| Wang and Chen (WC) | 56 | 100 | `Wang_Chen/`, `.txt` files with three-digit IDs |
| JD Logistics (JD) | 20 | 200-1,000 | `Liu_Tang_Yao/*.vrpsdptw` |

## Best solutions

Each file contains the best solution from 30 runs per instance in the main experiments. [WC](solutions/WC) minimizes fleet size first and distance second. [JD](solutions/JD) minimizes total cost.

[MIT License](LICENSE)
