# 6-DOF Robot Kinematics & Whole-Body RRT* Path Planning (C++17 / Eigen3)

Thư viện giải Động học thuận/nghịch và lập kế hoạch quỹ đạo tránh va chạm toàn thân (capsule-to-sphere) trong không gian khớp 6-DOF bằng **C++17** và **Eigen3**.

![6-DOF Simulation](simulation.gif)

## Chạy cục bộ
```bash
mkdir -p build && cd build
cmake .. && make -j$(nproc)
./robo_tests
./robo_sim
python3 ../scripts/visualize.py
