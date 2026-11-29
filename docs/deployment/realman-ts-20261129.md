# RealMan TS deployment captured on 2026-11-29

This independent repository continues the right-arm RealMan TS installation. It preserves the complete ancestry of `292e1bd9e4f326773f4e39c8e1c4b20f6ed95485` and the deployed base image source `5eacb4098eadcac5493f36ed84794e81ecc380c4`.

## Preserved versions

- `baseline/20261108` identifies the previous synchronized release.
- `main` contains current site configuration, the active Recorder frontend, the deployed Web bundle patch, the 5090 training console patches, and the source corresponding to the current MIPO overlay.
- `snapshot/robot-*-20261129` preserves each robot host worktree, including undeployed changes and older frontend bundles.
- `snapshot/server5090-console-20261129` preserves the console worktree against its original base.
- `history/robot/*` preserves the robot's original branch tips.

The source read from the base Bringup/Policy Bridge/Recorder images matched the deployed base commit. Bringup actually executes `/overlay/install/realman_bt/lib/realman_bt/realman_bt_executor`. Its MIPO source changes are included under the original `src/behavior` and `src/driver` package paths. Existing overlay preparation files are preserved under `scripts/mipo`. They document the original separate overlay build and are not an automatic deployment command for this checkout.

## Runtime mapping

| Component | Captured image ID |
| --- | --- |
| Bringup with MIPO overlay | `8690b8f6d95045e17c2787f6e587093664a2619d9c58ef42b6b92e3164e00e2b` |
| Web, Recorder and Policy Bridge base | `548fba09d82780c2013ef88962ed58cacea4bd2fca6bb45deb18dfb1c016e727` |
| 5090 training console | `88c286ea0496355ad8b63e0188e6e4045019d93ab3bcc5bce36017cdb73371a4` |

The active inference configuration is `pi05_realman_pick_v6_action_only`, checkpoint `p6_30k_b16_1gpu_nofile/29999`, in [openpi-realman-ts](https://github.com/3199763863-Ray/openpi-realman-ts). `control_pick.xml` preserves the standard right-arm carry and `control_pick_mipo.xml` preserves the current alternative integration. Site camera, joint-limit, recording and planner settings were captured from the host.

Complete raw Git directories, site files, container metadata, base image sources, overlay installation files and read hashes are preserved in the owner's local migration backup. Credentials and model weights are not Git artifacts. External images, checkpoints, datasets, robot calibration and the separately operated planner service must be supplied when recreating the deployment.

Migration only read the devices. The repository has not been rebuilt or deployed onto the robot. Actions are disabled during archival migration. Historical workflow and license files remain present.
