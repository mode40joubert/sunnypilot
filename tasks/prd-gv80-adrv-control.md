# PRD: GV80 2021 ADRV Longitudinal Control Port (KisaPilot → SunnyPilot)

## Overview
Port kisapilot's `adrvControl` longitudinal control approach into a fresh sunnypilot clone to enable full openpilot control (steering + acceleration/braking) on the Genesis GV80 2021 3.5T Prestige. The GV80 2021's ADAS ECU rejects standard UDS disable commands (`0x7F2822`), so the standard openpilot longitudinal path is blocked. KisaPilot's ADRV approach bypasses this by intercepting and modifying ADAS messages rather than disabling the ECU.

Target device: comma 3X (mici). Target repo: `/home/matt/carport/sunnykisa`.

## Goals
- Enable openpilot longitudinal control on Genesis GV80 2021 without ECU disable
- Validate every CAN message against actual vehicle captures before implementation
- Maintain full compatibility with all other sunnypilot-supported Hyundai/Genesis/Kia cars
- Provide curated comfort features: touch spoofing, radar tracks, jerk tuning, cut-in detection, resume-from-stop
- Add mici UI toggle for radar track configuration

## Quality Gates

These checks must pass for every user story:
- Every CAN message ID used must be proven present on the expected bus in one of the actual GV80 2021 captures (`candata.csv`, `candata2.csv`, `candata3.csv`, or `/home/matt/Downloads/*.zst`)
- `scons -j$(nproc)` — full build must compile (or the sunnypilot equivalent build command)
- No changes to existing car behavior — all modifications gated behind `adrvControl` or `GENESIS_GV80_2021` checks

## User Stories

### US-001: CAN Message Validation Matrix
**Description:** As a developer, I want a validated map of every message ID to its bus so that no code is written based on assumptions.

**Acceptance Criteria:**
- [ ] Parse `candata.csv`, `candata2.csv`, `candata3.csv` to build bus→message_id→frequency map
- [ ] Parse at least one `/home/matt/Downloads/*.zst` log for cross-reference
- [ ] Produce a validation matrix covering all messages from Design Section 1: `0x1ea`, `0x200`, `0x160`, `0x161`, `0x162`, `0x1a0`, `0x2af`, TCS, MDPS, CRUISE_BUTTONS, LFAHDA_CLUSTER
- [ ] For each message, record: ID (hex), bus number(s), frequency (Hz), data length, confirmed/missing
- [ ] Flag any message NOT found or found on unexpected bus
- [ ] Determine correct `adrvControl` detection formula for GV80 2021 (may differ from kisapilot's `0x1ea in fingerprint[cam_can]`)
- [ ] Save matrix as `docs/validation-matrix.md` in the sunnykisa repo

### US-002: GV80 2021 Car Definition
**Description:** As the system, I want the GV80 2021 defined as a known car platform so that it fingerprints and boots correctly.

**Acceptance Criteria:**
- [ ] Add `GENESIS_GV80_2021` to `values.py` with correct specs (mass: 2258, wheelbase: 2.95, steerRatio: 14.14)
- [ ] Flags set to `CANFD_HDA2 | MANDO_RADAR | ENABLE_BLINKERS` (no `CANFD_NO_RADAR_DISABLE`)
- [ ] Harness: `hyundai_q`
- [ ] Add fingerprint entry in `fingerprints.py` with firmware strings: `JX1 MFC AT USA LHD 1.00 1.02 99211-T6110 220513` (camera), `JX1_ SCC FHCUP 1.00 1.01 99110-T6100` (radar)
- [ ] Existing `GENESIS_GV80` (2023) definition unchanged

### US-003: adrvControl Detection & Interface
**Description:** As the system, I want to auto-detect whether the GV80 2021 supports ADRV control based on its CAN fingerprint so that longitudinal is enabled without ECU disable.

**Acceptance Criteria:**
- [ ] Add `adrvControl` detection in `interface.py` using message IDs validated in US-001
- [ ] Add `adrvAvailable` and `capacitiveSteeringWheel` detection
- [ ] When `adrvControl=True`: skip `disable_ecu()` call in `init()`
- [ ] When `adrvControl=True`: set `openpilotLongitudinalControl=True`, `sccBus=2`
- [ ] Set safety params: `CANFD_ADRV_CONTROL | CAMERA_SCC | LONG`
- [ ] Add `HyundaiSafetyFlags.CANFD_ADRV_CONTROL = 1024` to `values.py`
- [ ] All detection logic uses only message IDs proven in validation matrix

### US-004: Panda Safety — ADRV Control Flag
**Description:** As the system, I want the panda firmware to allow TX of ADRV messages so that openpilot's modified messages reach the car's actuators.

**Acceptance Criteria:**
- [ ] Fork sunnypilot panda submodule, point `sunnykisa` at the fork
- [ ] Add `CANFD_ADRV_CONTROL` flag (bit 10, value 1024) to `safety_hyundai.h`
- [ ] When ADRV flag set: whitelist TX for SCC_CONTROL, TCS, MDPS, STEERING_WHEEL, LFA, ADRV_0x160, ADRV_0x161, ADRV_0x162, ADRV_0x1ea, ADRV_0x200, CRUISE_BUTTONS on appropriate buses
- [ ] When ADRV flag set: skip ADAS ECU disable requirement
- [ ] All whitelisted message IDs validated against US-001 matrix
- [ ] No changes to safety behavior for non-ADRV cars

### US-005: ADRV CarState — Message Parsing
**Description:** As the system, I want to parse ADRV-specific CAN messages so that the controller has the data it needs.

**Acceptance Criteria:**
- [ ] Add state variables: `cruise_info`, `adrv_161_info`, `adrv_160_info`, `adrv_162_info`, `adrv_1ea_info`, `adrv_200_info`, `mdps_info`, `steer_touch_info`, `tcs_info_373`, `lfa_info`, `lfa_alt_info`, `lfahda_cluster_info`, `MainMode_ACC`, `ACCMode`, `LFA_ICON`
- [ ] Parse from `cp_cam` when `adrvControl=True`
- [ ] All parsed message IDs exist in validation matrix
- [ ] Non-adrvControl cars unaffected (all behind `if self.CP.adrvControl` guards)

### US-006: DBC Signal Verification
**Description:** As a developer, I want to confirm the DBC file has definitions for all ADRV messages so that the packer/parser can encode/decode them.

**Acceptance Criteria:**
- [ ] Check `hyundai_canfd.dbc` for: ADRV_0x160, ADRV_0x161, ADRV_0x162, ADRV_0x1ea, ADRV_0x200, TCS, STEERING_WHEEL, MDPS, LFA, LFA_ALT, SCC_CONTROL, LFAHDA_CLUSTER, CRUISE_BUTTONS
- [ ] For each, verify signal names match what kisapilot's code references (e.g., `ALERTS_1`, `TOUCH_DETECT`, `DriverBraking`, `ACC_REQ`, etc.)
- [ ] Add any missing message/signal definitions from kisapilot's DBC
- [ ] No modifications to existing signal definitions used by other cars

### US-007: ADRV Steering Path
**Description:** As the system, I want to send steering commands via the ADRV message path so that lateral control works without direct LKAS writes.

**Acceptance Criteria:**
- [ ] Add `create_steering_messages_adrv()` to `hyundaicanfd.py`
- [ ] Sends modified MDPS to CAM bus with torque spoof during engagement (frame % 1000 < 40)
- [ ] Sends LFA to ECAN with torque request or angle command
- [ ] Detects emergency steering from `ADRV_0x161.ALERTS_1` and passes through OEM steering
- [ ] Add `hyundai_crc8()` checksum function
- [ ] `carcontroller.py` calls this instead of `create_steering_messages` when `adrvControl=True`

### US-008: Capacitive Steering Wheel Touch Spoofing
**Description:** As a driver, I want the system to spoof steering wheel touch detection so that I don't get false hands-off-wheel warnings.

**Acceptance Criteria:**
- [ ] Add `create_steering_wheel()` to `hyundaicanfd.py`
- [ ] Spoofs `TOUCH_STAT=3`, random `TOUCH1`/`TOUCH2` values (35-50), incremented counter
- [ ] Correct CRC8 checksum on spoofed message
- [ ] Sent every 10 frames when `capacitiveSteeringWheel=True`
- [ ] Also sent within `create_steering_messages_adrv` during engagement windows
- [ ] Message `0x2af` (STEERING_WHEEL) confirmed on expected bus in validation matrix

### US-009: Longitudinal Control — SCC ADRV
**Description:** As the system, I want to send modified SCC_CONTROL messages so that openpilot controls acceleration and braking.

**Acceptance Criteria:**
- [ ] Add `create_acc_control_scc_adrv()` to `hyundaicanfd.py`
- [ ] Copies existing `cruise_info` from ADAS ECU, overwrites: ACCMode, MainMode_ACC, StopReq, aReqValue, aReqRaw, VSetDis, JerkLowerLimit, JerkUpperLimit, DISTANCE_SETTING
- [ ] Adds computed fields: NSCCOper, HUD_LEAD_INFO, TARGET_DISTANCE, InfoDisplay
- [ ] Clears safety fields: TakeOverReq=0, SysFailState=0, DriverAlert=0
- [ ] Sent to ECAN every 2 frames
- [ ] Add `HyundaiJerk` class with `make_jerk()` for smooth jerk computation
- [ ] Add `create_tcs_messages()` — spoof DriverBraking=0 on TCS to CAM bus every 2 frames

### US-010: ADAS Button Engagement
**Description:** As the system, I want to auto-engage ACC and LFA via button spoofing so that the ADAS system activates when openpilot enables.

**Acceptance Criteria:**
- [ ] Add `canfd_toggle_adas()` method to carcontroller
- [ ] When openpilot enabled but ACC not active: spoof ADAPTIVE_CRUISE_MAIN_BTN or CRUISE_BUTTONS
- [ ] When lat active but LFA_ICON=0: spoof LFA_BTN
- [ ] Uses trigger timers with cooldown to avoid button flooding
- [ ] Button messages sent within `create_ccnc_messages` on CAM bus

### US-011: HUD & Cluster Messages
**Description:** As a driver, I want the instrument cluster to show correct speed, distance, lane lines, and icons so that I have situational awareness.

**Acceptance Criteria:**
- [ ] Add `create_ccnc_messages()` to `hyundaicanfd.py`
- [ ] ADRV_0x161 (every 5 frames): set speed, distance bars, lead indicators, lane lines, LFA/HDA icons, suppress nuisance alerts
- [ ] ADRV_0x160 (every 2 frames): clear LFA_FAULT
- [ ] ADRV_0x162 (every 5 frames): lead vehicle distance/type overlay
- [ ] ADRV_0x1ea (every 5 frames): side vehicle detection overlay
- [ ] ADRV_0x200 (every 5 frames): cruise params passthrough
- [ ] All ADRV message IDs confirmed in validation matrix

### US-012: Cut-In Detection
**Description:** As a driver, I want the system to detect vehicles cutting into my lane so that acceleration is smoothed during cut-in events.

**Acceptance Criteria:**
- [ ] Add cut-in detection logic using lead distance rapid change + relative speed
- [ ] Timer-based: `cut_in_run_timer` tracks duration of cut-in event
- [ ] During cut-in: reduce acceleration response to avoid harsh braking
- [ ] Integrates with existing sunnypilot longitudinal planner signals

### US-013: Resume From Stop
**Description:** As a driver, I want the system to auto-resume from a traffic stop when the lead vehicle pulls away so that I don't have to press the resume button manually.

**Acceptance Criteria:**
- [ ] Detect standstill with lead present (`lead_distance > 0`, `vEgo <= 0.3`)
- [ ] Track lead distance changes while stopped
- [ ] When lead pulls away (distance increases by >= 0.1m): send resume button press
- [ ] Only resume when `standstill_status` is confirmed (not false triggers)

### US-014: Radar Track Enabling
**Description:** As a driver, I want the option to enable radar track data so that openpilot has richer perception of surrounding vehicles.

**Acceptance Criteria:**
- [ ] Add `enable_radar_tracks()` function using ISO-TP query to 0x7d0
- [ ] Writes DataID 0x0142 with config `\x00\x00\x00\x01\x00\x01`
- [ ] Gated behind `EnableRadarTracks` param
- [ ] Called during `init()` when param enabled
- [ ] Returns success/failure, stored in `EnableRadarTracksResult` param

### US-015: Mici UI — Radar Toggle
**Description:** As a user, I want a settings toggle on my comma 3X to configure radar track mode so that I can enable/disable it without SSH.

**Acceptance Criteria:**
- [ ] Add `HyundaiRadar` param (values: 0=off, 1=lead only, 2=full radar)
- [ ] Add toggle to `selfdrive/ui/mici/layouts/settings/toggles.py`
- [ ] Param wired to `EnableRadarTracks` check in `interface.py`
- [ ] Add param to `common/params_keys.h` and `sunnypilot/selfdrive/car/interfaces.py`

## Functional Requirements
- FR-1: All message IDs must be validated against actual GV80 2021 CAN captures before implementation
- FR-2: `adrvControl` must auto-detect from CAN fingerprint — no manual configuration required
- FR-3: When `adrvControl=True`, the system must NOT attempt to disable any ECU
- FR-4: Modified SCC_CONTROL must copy all unmodified fields from the ADAS ECU's original message
- FR-5: Panda safety must whitelist only the specific messages needed, on the specific buses needed
- FR-6: All new code paths must be gated behind `adrvControl` or `GENESIS_GV80_2021` checks — zero impact on other cars
- FR-7: Emergency steering passthrough: if ADRV_0x161.ALERTS_1 indicates emergency, pass through OEM steering unmodified
- FR-8: CRC8 checksums must be computed for STEERING_WHEEL messages

## Non-Goals
- Full KisaCruiseControl class (speed limit, OSM, curve speed from maps)
- Speed bump detection/deceleration
- Navigation-based speed control
- Custom jerk tuning UI/params (use hardcoded kisa defaults)
- Support for other Genesis/Hyundai models via adrvControl (GV80 2021 only for now)
- Angle-based steering control (`isAngleControl` path) — torque control only

## Technical Considerations
- Sunnypilot uses `opendbc_repo/opendbc/car/hyundai/` structure (same as kisapilot) — direct code comparison possible
- CarParams struct may need `adrvControl` field added to cereal — alternatively, use an existing sunnypilot param mechanism
- Kisapilot's `create_ccnc_messages` references `CS.MD` (model data) for some features — verify sunnypilot equivalent
- HDA2 bus mapping: ACAN=bus 0, ECAN=bus 1, CAM=bus 2 — must be confirmed against captures
- The `copy.copy()` pattern for message modification is critical — must deep copy dicts to avoid mutating parsed state

## Success Metrics
- GV80 2021 fingerprints correctly and boots openpilot
- Steering control works via ADRV path
- Longitudinal control works — openpilot accelerates, decelerates, and stops
- No ADAS ECU faults or warnings on instrument cluster
- Cut-in events produce smooth deceleration (no harsh braking)
- Resume from stop works in traffic
- All other Hyundai/Genesis/Kia cars unaffected

## Open Questions
- Is `0x1ea` on bus 2 (CAM) for the GV80 2021, or only bus 1 (ECAN)? US-001 resolves this.
- Does the sunnypilot CarParams cereal struct support custom boolean fields like `adrvControl`? May need to use a param or flag instead.
- Does the sunnypilot DBC (`hyundai_canfd.dbc`) already have ADRV message definitions, or do we need kisapilot's DBC?
- What's the correct `hud_control` field mapping in sunnypilot for `leadLeftDist`, `leadRightDist`, `leadRadar`? These may be kisapilot-specific extensions.
