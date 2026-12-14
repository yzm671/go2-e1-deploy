# Sources and changes

This is an independent Go2 deployment experiment. It has no manufacturer endorsement or hardware certification.

- The C++ controller and common deployment headers derive from [Unitree RL Lab at 4960b847](https://github.com/unitreerobotics/unitree_rl_lab/tree/4960b84732b0c2ec593dccbfe963fda1bcd7b1e3), copyright Unitree Robotics. The [Apache License 2.0](LICENSE) applies to that source. Local changes cover Go2 policy loading, scheduling and shutdown, state snapshots, validation, DDS communication, build configuration and loopback testing.
- Go2 mesh assets and model XML come from [Unitree MuJoCo at 1eb6642e](https://github.com/unitreerobotics/unitree_mujoco/tree/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/unitree_robots/go2). The [BSD 3-Clause notice](deploy/robots/go2/config/policy/e1_26700/sim/LICENSE) accompanies the model. This project adds the flat test scene and normalizes text whitespace.
- Microsoft ONNX Runtime 1.22.0 headers retain their [MIT license](deploy/thirdparty/onnxruntime-linux-x64-1.22.0/LICENSE) and [third-party notices](deploy/thirdparty/onnxruntime-linux-x64-1.22.0/ThirdPartyNotices.txt). The runtime library is supplied by the local installation.
- E1 iteration 26700 is a locally trained experimental policy. Reference trajectories and example telemetry are simulation data. The included reference results do not establish real-hardware safety or performance. New project code is supplied under the [Apache License 2.0](LICENSE).
