# First-week security review: PX4 Autopilot fork

Repository: `COG-GTM/PX4-Autopilot`, commit `2c47a16f56` (7 September 2026).
Review date: 28 November 2026. Defensive review only. Every proof ran on one workstation, either in the project's software-in-the-loop (SITL) simulator or in the simulator's test build. Nothing was sent to a real aircraft, and nothing was opened on the upstream PX4 project.

## Part 1. Summary for the chief executive

### What was looked at

Every place the flight software accepts data from outside the vehicle: the telemetry and command link, parameter changes, firmware and bootloader updates, log and file transfer, the companion-computer link, and the radio control receiver. Page 2 maps each one to the source files that read it.

Three areas were reviewed in depth because they take the most untrusted data with the least checking:

1. The MAVLink (Micro Air Vehicle Link, the telemetry and command protocol) receiver, including message signing.
2. Log download and file transfer over MAVLink.
3. The radio control (RC) decoders.

### What was found

| # | Finding | Status | Severity |
|---|---|---|---|
| 1 | A short sequence of ordinary log-download messages stops the autopilot process. | Confirmed in the simulator | High |
| 2 | The ST24 radio control decoder can write past the end of its buffer. | Confirmed by a test under a memory checker | High |
| 3 | File transfer can create or empty files outside the storage card on real flight controllers. | Suspected (read only) | High |
| 4 | An error path in directory listing can overwrite memory. | Suspected (read only) | Medium |
| 5 | Message signing is off by default; with it off, every command is accepted from anyone on the link. | Confirmed by reading and by finding 1 | Design risk |
| 6 | With signing on, traffic messages are still accepted unsigned on every link. | Suspected (read only) | Medium |
| 7 | A missing size check in code that runs only in a simulation mode. | Suspected (read only) | Low |

None of these is new. Findings 1 to 4 and 6 were already fixed in the upstream project after this fork was last updated. Finding 7 is still present upstream and affects a simulation mode only, so its details are held back from this report.

The main result is the gap itself. This fork is 1,193 changes behind upstream and has no changes of its own. It sits 603 changes after the `v1.18.0-beta1` pre-release and was never moved to the finished `v1.18.0` release of 23 November 2026. Several security fixes landed in that gap.

### What was fixed

Two fixes are open for review on this fork, each with a test that fails before the fix and passes after. Neither is merged.

- Finding 1: https://github.com/COG-GTM/PX4-Autopilot/pull/4
- Finding 2: https://github.com/COG-GTM/PX4-Autopilot/pull/5

Findings 3 and 4 were not fixed here. They could not be reproduced in the simulator, and a fix without a proof and a test did not meet the bar set for this review.

### What to do next

1. **This week:** review and merge the two fixes.
2. **This month:** move the fork to the `v1.18.0` release. That brings the fixes for findings 1, 3 and 4. Findings 2 and 6 are fixed only on the upstream development branch: keep the fix from this review for finding 2, and take the upstream change for finding 6 when the fork next moves forward.
3. **Before any production flight:** turn on MAVLink message signing, which applies to every link at once including USB, and treat the signing key as a secret. Load the same key on every ground station and companion computer first, because their unsigned commands are refused once signing is on. Without it, anyone who can reach the radio link can command the vehicle.
4. **Ongoing:** check the fork against upstream security fixes every week, and run the simulator tests with the memory checker on every change. Both can be automated.

### Limits of this review

One working session. No hardware was tested, so anything that only happens on a real flight controller is marked suspected. The bootloader, the companion-computer link and the CAN (Controller Area Network) bus were mapped but not reviewed in depth.

---

## Part 2. Attack surface map

Paths are relative to the repository root. "Signing" means MAVLink version 2 message signing.

| Input | How it reaches the vehicle | Files that parse it | Check on the sender |
|---|---|---|---|
| MAVLink messages | Telemetry radio, USB, Ethernet, Wi-Fi | `src/modules/mavlink/mavlink_receiver.cpp` (dispatch at `handle_message`), `mavlink_main.cpp` (forwarding), `mavlink_mission.cpp`, `mavlink_timesync.cpp`, `mavlink_sign_control.cpp` | Signing, off by default |
| Remote shell over MAVLink | `SERIAL_CONTROL` message | `src/modules/mavlink/mavlink_receiver.cpp`, `mavlink_shell.cpp` | Signing only |
| Parameter updates | MAVLink `PARAM_SET` and related; CAN parameter bridge | `src/modules/mavlink/mavlink_parameters.cpp`, `src/lib/parameters/parameters.cpp`, `src/drivers/uavcan/uavcan_main.cpp` | Signing only. Range limits in parameter metadata are not enforced on write. |
| File transfer | MAVLink `FILE_TRANSFER_PROTOCOL` | `src/modules/mavlink/mavlink_ftp.cpp` | Signing only; path checks in `_validatePath` and `_validatePathIsWritable` |
| Log transfer | MAVLink `LOG_REQUEST_*`, `LOG_ERASE`; log streaming | `src/modules/mavlink/mavlink_log_handler.cpp`, `mavlink_ulog.cpp` | Signing only |
| Firmware and bootloader update | USB or serial to the bootloader; update file on the storage card; CAN firmware server | `platforms/nuttx/src/bootloader/common/bl.c`, `image_toc.c`, `crypto.c`; `src/systemcmds/bl_update/bl_update.cpp`; `src/drivers/bootloaders/boot_app_shared.c`; `src/drivers/uavcan/uavcan_servers.cpp` | Image signature check only on boards built with the secure bootloader option |
| Companion-computer link | Serial or UDP (User Datagram Protocol) to an onboard computer | `src/modules/uxrce_dds_client/uxrce_dds_client.cpp`, `vehicle_command_srv.cpp`, `srv_base.cpp`; `src/modules/zenoh/zenoh.cpp`; MAVLink "onboard" instances use the MAVLink files above | None in the flight software; trust is assumed |
| Radio control input | Receiver serial port | `src/drivers/rc_input/RCInput.cpp`; `src/lib/rc/sbus.cpp`, `dsm.cpp`, `st24.cpp`, `sumd.cpp`, `crsf.cpp`, `ghst.cpp`, `common_rc.cpp`; `src/drivers/rc/crsf_rc/CrsfParser.cpp`, `ghst_rc/`, `dsm_rc/`, `sbus_rc/` | Per-protocol checksum only |
| Radio control over MAVLink | `MANUAL_CONTROL`, `RC_CHANNELS_OVERRIDE` | `src/modules/mavlink/mavlink_receiver.cpp` | Signing only |
| Satellite positioning and correction data | Receiver serial port; MAVLink `GPS_RTCM_DATA` | `src/drivers/gps/`, `src/modules/mavlink/mavlink_receiver.cpp` | None on the serial port; signing only for the MAVLink message |
| CAN bus peripherals | DroneCAN and Cyphal nodes | `src/drivers/uavcan/`, `src/drivers/cyphal/` | None |
| Simulator link | MAVLink `HIL_*` messages in simulation mode; `HIL_GPS` also in normal mode when the parameter `MAV_USEHILGPS` is set and the message carries the vehicle's own system identifier; the simulator's own socket in SITL | `src/modules/mavlink/mavlink_receiver.cpp`; `src/modules/simulation/simulator_mavlink/` (separate receiver, no signing) | Mode flag or parameter, plus signing, on the MAVLink receiver; none on the simulator socket |

---

## Part 3. Appendix for engineers

### 3.1 Version

- `git describe`: `v1.18.0-beta1-603-g2c47a16f56`. The fork's `main` is an ancestor of upstream `main`, with no fork-only commits.
- Upstream `main` on 28 November 2026 is 1,193 commits ahead.
- Upstream tag `v1.18.0` (23 November 2026) holds 235 commits the fork lacks. `SECURITY.md` in this fork lists 1.17.x and 1.16.x as supported; a development snapshot between a beta and a release is on neither line.

### 3.2 Method

- Built `px4_sitl_default` and ran it headless with the built-in quadcopter simulation.
- Sent MAVLink from a local Python script (pymavlink) to the simulator's ground-station port. Crashes were captured under the GNU debugger (gdb).
- Built the `px4_sitl_test` binary with AddressSanitizer, a compiler memory checker, and ran the `rc_tests` module.
- Compared each candidate with upstream `main` and the `v1.18.0` tag by commit and by code.
- Proof scripts stay on the review machine. Each fix pull request carries a regression test for a fault that upstream has already fixed in public.

### 3.3 Findings

Severity uses a four-level scale: critical, high, medium, low. A fault that stops flight software or corrupts its memory from an outside input is rated high. It is lowered one level when it needs a non-default mode.

#### Finding 1. Log erase leaves a closed file in use (confirmed in SITL)

- **Where:** `src/modules/mavlink/mavlink_log_handler.cpp:330` (`handle_log_erase`) and `:203` (`state_sending_data`).
- **What:** erase closes the open log file but keeps the entry, the log count and the listed flag. A later data request for the same identifier calls `ftell()` on a null pointer.
- **Reachable because:** log messages are dispatched for every MAVLink link and need no signing unless signing is configured. This build's erase handler also does not check the target system or the arming state.
- **Evidence:** 3 of 3 runs ended with a segmentation fault in `ftell(fp=0x0)` on the receiver thread; the autopilot process exited. On a flight controller the expected result is a hard fault and reboot; that was not tested.
- **Severity:** high. Loss of the flight software from an unauthenticated link.
- **Upstream:** known. Fixed on `main` by `d694bf0d53` (PX4 pull request 29831, 16 November 2026) and present in `v1.18.0`.
- **Fix:** https://github.com/COG-GTM/PX4-Autopilot/pull/4. New test `test/test_mavlink_log_protocol.py`: both "vehicle still responding" checks fail before the fix; all checks pass after.

#### Finding 2. ST24 decoder writes past its buffer (confirmed by test, not in simulated flight)

- **Where:** `src/lib/rc/st24.cpp:147`.
- **What:** all RC decoders share one global buffer, `rc_decode_buf`. `RCInput` rotates between decoders while detecting the protocol and does not reset their state. If another decoder overwrites the shared length byte while ST24 is mid-frame, the ST24 write index never reaches its end condition and writes one byte per input byte past the buffer.
- **Reachable because:** the bytes come from the RC receiver port. It needs protocol detection to be running, which is the case at start-up and after signal loss.
- **Evidence:** AddressSanitizer reports `global-buffer-overflow`, write of size 1, 0 bytes to the right of `rc_decode_buf` (71 bytes). SITL has no RC serial port, so this was not shown in simulated flight.
- **Severity:** high. Memory corruption in flight software from radio input. What gets overwritten depends on the board's memory layout and was not studied.
- **Upstream:** known. Fixed on `main` by `32c68d75c8` (PX4 pull request 29693, 17 November 2026). Not in `v1.18.0`. A follow-up, `73939d4c36` (pull request 29847), removes the shared state altogether.
- **Fix:** https://github.com/COG-GTM/PX4-Autopilot/pull/5. Test `crossProtocolSharedUnionOobTest`: aborts before, all 11 RC tests pass after.

#### Finding 3. File transfer write check is missing at open (suspected)

- **Where:** `src/modules/mavlink/mavlink_ftp.cpp:511` (`_workOpen`).
- **What:** create and open-for-write requests check only for `..` in the path. The check that confines writes to the storage card runs later, in the write handler, and against a scratch buffer that other requests overwrite. Open-for-write truncates the file, so the damage is done before any check.
- **Why suspected only:** the confinement check is compiled only for NuttX, the real-time operating system on flight controllers. In SITL it always passes, so the simulator cannot show the difference.
- **Severity:** high if confirmed.
- **Upstream:** known. Fixed by `0084d9d347` and `fd04678b67` (pull requests 28584 and 28652, September 2026); present in `v1.18.0`.

#### Finding 4. Directory listing error path (suspected)

- **Where:** `src/modules/mavlink/mavlink_ftp.cpp:396` and `:312`.
- **What:** when reading a directory fails with the reply buffer exactly full, two bytes are written past it. The reply code then computes a negative length that becomes a very large `memset`.
- **Why suspected only:** it needs a directory read to fail at a precise point, which was not achieved in the simulator.
- **Severity:** medium. Real memory corruption, hard to trigger on purpose.
- **Upstream:** known. Fixed by `2028113139` (pull request 28602); present in `v1.18.0`.

#### Finding 5. Message signing is optional and off by default (design risk)

- **Where:** `src/modules/mavlink/mavlink_sign_control.cpp` (`accept_unsigned`).
- **What:** when no key is set, every message is accepted. That includes the remote shell, parameter writes, file transfer and arming commands.
- **Checked and found sound:** with a key set, an unsigned key-change message is dropped by the parser before `check_for_signing` runs, key changes are refused while armed, and the key-change message is never forwarded.
- **Upstream:** same design. Upstream has since fixed data races in signing (`888b0a942d`, pull request 28697) and a send-buffer size for signed frames (`0a33696cb9`, pull request 29164). Neither was reproduced here.

#### Finding 6. Traffic messages accepted unsigned on every link (suspected)

- **Where:** `src/modules/mavlink/mavlink_sign_control.cpp:51`.
- **What:** with signing on, `ADSB_VEHICLE` and `COLLISION` are still accepted unsigned on all links. A sender on any link could feed false aircraft to traffic avoidance.
- **Severity:** medium. Read only.
- **Upstream:** changed on `main` to accept these only on a link configured for a traffic receiver. Not in `v1.18.0`.

#### Finding 7. Missing size check in a simulation mode (suspected)

- **What:** a value that can be set from outside is used as a size without a check against the storage it fills.
- **Reachable only** in hardware-in-the-loop simulation mode, which is not used in flight. Read only.
- **Severity:** low.
- **Upstream:** same code on `main`, so not known to be fixed. For that reason the file, line and trigger are left out of this report. They are held on the review machine. When the owner decides to report it, follow the upstream `SECURITY.md`: propose a tested fix, and keep the way to trigger the fault private.

### 3.4 Reviewed and found adequate at this commit

- `mavlink_receiver.cpp`: length and index checks on motor-controller settings, tunnel payload, correction data and debug strings.
- `mavlink_ftp.cpp`: payload size check before any use, string termination, `..` rejection, bounded read and write.
- `mavlink_log_handler.cpp`: log identifier and offset checks, bounded directory recursion.

### 3.5 Not covered

- No hardware, no NuttX build, no bootloader run.
- Companion-computer link, CAN and satellite receiver drivers: mapped only.
- Upstream fixes in the gap that were not examined one by one. To list them, fetch the upstream tags (`git fetch https://github.com/PX4/PX4-Autopilot.git --tags`) and search `git log 2c47a16f56..v1.18.0` for `fix(`.
- `PX4_ASAN=1 make tests` does not finish on the review machine because the bundled fuzzing library fails to compile there, so only `rc_tests` ran under the memory checker.
- The new Python test is not wired into continuous integration.
