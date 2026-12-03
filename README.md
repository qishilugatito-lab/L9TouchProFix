# L9TouchProFix — experimental VR tracking research

A C++17 research project investigating positional tracking discontinuities, frozen poses and recovery behavior in VR controllers, with a focus on Meta Quest Touch Pro controllers used with PC VR.

## Scope of this snapshot

This is an offline research extract of experimental version 1.0C.5. It includes a positional fault estimator, bounded diagnostic logging, historical estimator baselines and synthetic regression tests. It does not include a live SteamVR driver, installer, binary releases, raw participant telemetry or private logs.

The estimator distinguishes raw observations from proposed compensation, maintains uncertainty over possible tracking offsets and can abstain when correction might worsen the pose. Orientation is corroborating evidence from the same tracker, not independent ground truth. The research does not modify controller firmware.

## Run the offline tests

Use a C++17 compiler on Linux or a suitable desktop C++ toolchain:

    g++ -O2 -std=c++17 src/test_linux.cpp -o l9-tests
    ./l9-tests

The tests use synthetic and simplified regression scenarios. They are not proof of hardware repair or safety in live VR.

## Status and limitations

The experimental 1.0C.5 candidate has unresolved regressions in ambiguous tracking events, recovery behavior and performance. Automatic live compensation has not been approved. The public extract is intended for offline research, reproducibility and community review, not as a ready-to-install tracking fix. No public download or adoption metrics are claimed.

## Roadmap

- Improve fault detection and uncertainty-aware abstention.
- Compare angular and positional event timing without assuming ground truth.
- Expand reproducible regression cases and independent validation.
- Document limitations and evaluate passive diagnostics before considering live compensation.

## Privacy and licensing

Raw recordings and identifying participant information are deliberately excluded. Historical dependencies' license notices are preserved under licenses/. This is an independent research project, not affiliated with Meta, Valve or VRChat.

## Local validation

On 2026-12-03, the portable test subset was compiled using clang++ (C++17) on Windows and completed 3,055 checks successfully (exit code 0). This does not certify the live driver or resolve the known experimental limitations.
