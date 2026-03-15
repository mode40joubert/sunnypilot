# GV80 2021 ADRV Longitudinal Control Implementation Plan

> **For agentic workers:** REQUIRED: Use superpowers:subagent-driven-development (if subagents available) or superpowers:executing-plans to implement this plan. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Enable openpilot longitudinal control on Genesis GV80 2021 by porting kisapilot's adrvControl approach into sunnypilot — intercepting and modifying ADAS messages rather than disabling the ECU.

**Architecture:** Surgical graft approach — add adrvControl as a new parallel code path within existing sunnypilot Hyundai files. All new code gated behind `adrvControl` detection. Safety code lives in `opendbc_repo/opendbc/safety/`, not in panda submodule (no panda fork needed).

**Tech Stack:** Python (openpilot car interface), C (opendbc safety), DBC (CAN message definitions)

**Spec:** `tasks/prd-gv80-adrv-control.md`

---

## File Map

### Files to Create
- `docs/validation-matrix.md` — CAN message validation results
- (No new Python modules — all code goes into existing files)

### Files to Modify
- `opendbc_repo/opendbc/car/hyundai/values.py` — GV80 2021 car def, safety flag
- `opendbc_repo/opendbc/car/hyundai/fingerprints.py` — GV80 2021 FW strings
- `opendbc_repo/opendbc/car/hyundai/interface.py` — adrvControl detection, init bypass
- `opendbc_repo/opendbc/car/hyundai/carstate.py` — ADRV message parsing
- `opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py` — new message creation functions
- `opendbc_repo/opendbc/car/hyundai/carcontroller.py` — adrvControl branch
- `opendbc_repo/opendbc/safety/modes/hyundai_canfd.h` — ADRV safety TX whitelist
- `opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc` — verify/add ADRV signal defs
- `common/params_keys.h` — HyundaiRadar param
- `sunnypilot/selfdrive/car/interfaces.py` — HyundaiRadar param init
- `selfdrive/ui/mici/layouts/settings/toggles.py` — radar toggle UI

### Reference Files (read-only)
- `/home/matt/carport/sunnypilot.old/candata.csv` — GV80 2021 CAN captures
- `/home/matt/carport/sunnypilot.old/candata2.csv`
- `/home/matt/carport/sunnypilot.old/candata3.csv`
- `/home/matt/Downloads/*.zst` — route logs

---

## Chunk 1: Validation & Car Definition (Tasks 1-3)

### Task 1: CAN Message Validation Matrix

**Files:**
- Read: `/home/matt/carport/sunnypilot.old/candata.csv`, `candata2.csv`, `candata3.csv`
- Create: `/home/matt/carport/sunnykisa/docs/validation-matrix.md`

- [ ] **Step 1: Parse all three CSV files to build bus→message_id→frequency map**

Write a one-off Python script to analyze the CAN data:

```python
import csv
from collections import defaultdict

files = [
    '/home/matt/carport/sunnypilot.old/candata.csv',
    '/home/matt/carport/sunnypilot.old/candata2.csv',
    '/home/matt/carport/sunnypilot.old/candata3.csv',
]

# bus -> addr -> count
bus_msg_count = defaultdict(lambda: defaultdict(int))
bus_msg_dlen = defaultdict(lambda: defaultdict(set))

for f in files:
    with open(f) as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            addr = int(row['addr'], 16)
            bus = int(row['bus'])
            dlen = len(row['data']) // 2 - 1  # hex pairs minus 0x prefix
            bus_msg_count[bus][addr] += 1
            bus_msg_dlen[bus][addr].add(dlen)
```

Run it and capture output.

- [ ] **Step 2: Check each required message ID**

For each of the following, record which bus(es) it appears on and its frequency:
- `0x1ea` (ADRV_0x1ea) — adrvControl detection
- `0x200` (ADRV_0x200) — adrvAvailable detection
- `0x160` (ADRV_0x160) — LFA fault
- `0x161` (ADRV_0x161) — HUD cluster
- `0x162` (ADRV_0x162) — lead tracking
- `0x1a0` (SCC_CONTROL) — cruise info
- `0x2af` (STEERING_WHEEL) — capacitive touch
- `0x175` (TCS) — brake state
- `0xea` (MDPS) — steering feedback
- `0x1cf` (CRUISE_BUTTONS) — button state
- `0x1e0` (LFAHDA_CLUSTER) — HDA/LFA icons
- `0x12a` (LFA) — steering command
- `0x50` (LKAS) — LKA steering check
- `0x110` (LKAS_ALT) — LKA alt check

- [ ] **Step 3: Determine bus mapping for HDA2 GV80 2021**

For a non-LKA-steering HDA2 car, the bus mapping should be:
- ECAN = bus 0, ACAN = bus 1, CAM = bus 2

Verify by checking which bus has the button messages (0x1cf should be on ECAN) and which bus has SCC_CONTROL (should be on CAM for camera SCC cars).

- [ ] **Step 4: Determine correct adrvControl detection formula**

Kisapilot uses: `(not lka_steering) and (0x1ea in fingerprint[cam_can])`

Check if `0x1ea` is on bus 2 (CAM). If not, adapt the detection. Also check `0x200` for adrvAvailable.

- [ ] **Step 5: Write validation matrix document**

Save to `docs/validation-matrix.md` with format:
```markdown
| Message | ID (hex) | Expected Bus | Found Bus(es) | Frequency | Data Len | Status |
```

Flag any missing messages or bus mismatches.

- [ ] **Step 6: Commit**

```bash
git add docs/validation-matrix.md
git commit -m "docs: CAN message validation matrix for GV80 2021 ADRV control"
```

---

### Task 2: GV80 2021 Car Definition

**Files:**
- Modify: `opendbc_repo/opendbc/car/hyundai/values.py:607-611` (after GENESIS_GV80)
- Modify: `opendbc_repo/opendbc/car/hyundai/fingerprints.py`

- [ ] **Step 1: Add GENESIS_GV80_2021 platform config in values.py**

After the existing `GENESIS_GV80` definition (line ~611), add:

```python
  GENESIS_GV80_2021 = HyundaiCanFDPlatformConfig(
    [HyundaiCarDocs("Genesis GV80 2021", "All", car_parts=CarParts.common([CarHarness.hyundai_q]))],
    CarSpecs(mass=2258, wheelbase=2.95, steerRatio=14.14),
    flags=HyundaiFlags.MANDO_RADAR | HyundaiFlags.ENABLE_BLINKERS,
  )
```

Note: No `CANFD_NO_RADAR_DISABLE` — adrvControl bypasses this. No explicit `CANFD_HDA2` — `HyundaiCanFDPlatformConfig.init()` adds `CANFD` automatically, and HDA2 is detected dynamically from the fingerprint.

- [ ] **Step 2: Add fingerprint entry**

In `fingerprints.py`, add after the existing `GENESIS_GV80` entry:

```python
  CAR.GENESIS_GV80_2021: {
    (Ecu.fwdCamera, 0x7c4, None): [
      b'\xf1\x00JX1 MFC  AT USA LHD 1.00 1.02 99211-T6110 220513',
    ],
    (Ecu.fwdRadar, 0x7d0, None): [
      b'\xf1\x00JX1_ SCC FHCUP      1.00 1.01 99110-T6100         ',
    ],
  },
```

- [ ] **Step 3: Verify existing GV80 2023 is unchanged**

Read the `GENESIS_GV80` definition and confirm it still has `flags=HyundaiFlags.RADAR_SCC`.

- [ ] **Step 4: Commit**

```bash
git add opendbc_repo/opendbc/car/hyundai/values.py opendbc_repo/opendbc/car/hyundai/fingerprints.py
git commit -m "feat(hyundai): add Genesis GV80 2021 car definition"
```

---

### Task 3: Add HyundaiSafetyFlags.CANFD_ADRV_CONTROL

**Files:**
- Modify: `opendbc_repo/opendbc/car/hyundai/values.py:60-70`

- [ ] **Step 1: Add the safety flag**

In the `HyundaiSafetyFlags` enum (after `ALT_LIMITS_2 = 512`), add:

```python
  CANFD_ADRV_CONTROL = 1024
```

- [ ] **Step 2: Commit**

```bash
git add opendbc_repo/opendbc/car/hyundai/values.py
git commit -m "feat(hyundai): add CANFD_ADRV_CONTROL safety flag"
```

---

## Chunk 2: Detection, Safety & CarState (Tasks 4-6)

### Task 4: adrvControl Detection in interface.py

**Files:**
- Modify: `opendbc_repo/opendbc/car/hyundai/interface.py:32-161` (_get_params)
- Modify: `opendbc_repo/opendbc/car/hyundai/interface.py:231-245` (init)

- [ ] **Step 1: Add adrvControl detection in _get_params**

After the CANFD block's gear detection (~line 74), before the safety config setup (~line 76), add:

```python
      # ADRV control: intercept and modify ADAS messages instead of disabling ECU
      # Detection based on validation matrix results from Task 1
      # adrvControl = True when car has ADRV messages on CAM bus and is not LKA steering
      ret.adrvControl = (not lka_steering) and (0x1ea in fingerprint[cam_can])  # adjust bus based on validation
      ret.adrvAvailable = (lka_steering and 0x200 in fingerprint[CAN.ECAN]) or 0x200 in fingerprint[cam_can]
      ret.capacitiveSteeringWheel = 0x2af in fingerprint[CAN.ECAN] or 0x2af in fingerprint[CAN.ACAN] or 0x2af in fingerprint[cam_can]
```

NOTE: The exact fingerprint bus for `0x1ea` must be confirmed by Task 1 validation. If it's on ECAN (bus 0 for non-LKA HDA2), adjust detection accordingly.

- [ ] **Step 2: Wire adrvControl to longitudinal enablement**

After adrvControl detection, modify the longitudinal availability logic. Before the safety config block:

```python
      if ret.adrvControl:
        ret.alphaLongitudinalAvailable = True  # adrvControl bypasses ECU disable requirement
```

- [ ] **Step 3: Add safety param for ADRV**

After the existing CAMERA_SCC safety param (~line 88):

```python
      if ret.adrvControl:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_ADRV_CONTROL.value
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value
```

- [ ] **Step 4: Skip disable_ecu when adrvControl in init()**

Modify the `init()` method. The condition at line ~236 currently checks:
```python
if CP.openpilotLongitudinalControl and not ((CP.flags & (HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC)) or ...):
```

Add `adrvControl` check. NOTE: `CP.adrvControl` may not exist on the stock CarParams struct. Check if sunnypilot has extended CarParams or if we need to use a different mechanism (e.g., checking the safety param flag). The approach depends on whether cereal's CarParams has been extended.

If CarParams doesn't have adrvControl, use the safety param:
```python
    adrv_control = (CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ADRV_CONTROL.value) != 0
    if CP.openpilotLongitudinalControl and not ((CP.flags & (HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC)) or
                                                (CP_SP.flags & HyundaiFlagsSP.ENHANCED_SCC) or adrv_control):
```

- [ ] **Step 5: Check how to persist adrvControl flag for carcontroller/carstate**

Investigate: does sunnypilot's `CarParamsSP` support custom fields? Check `opendbc_repo/opendbc/sunnypilot/car/hyundai/values.py` for `HyundaiFlagsSP` — we may add a flag there instead of modifying cereal.

- [ ] **Step 6: Commit**

```bash
git add opendbc_repo/opendbc/car/hyundai/interface.py
git commit -m "feat(hyundai): add adrvControl detection and init bypass for GV80 2021"
```

---

### Task 5: Safety TX Whitelist for ADRV Control

**Files:**
- Modify: `opendbc_repo/opendbc/safety/modes/hyundai_canfd.h`

- [ ] **Step 1: Add ADRV control TX message set**

After the existing `HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS` macro (~line 272), add a new TX set for ADRV control. This needs to whitelist all messages we'll send:

```c
// ADRV control: intercept/modify ADAS messages (no ECU disable needed)
// Messages sent to ECAN (bus 0 for non-LKA HDA2):
//   LFA (0x12A), LFAHDA_CLUSTER (0x1E0), SCC_CONTROL (0x1A0),
//   ADRV_0x160 (0x160), ADRV_0x161 (0x161), ADRV_0x162 (0x162),
//   ADRV_0x1ea (0x1EA), ADRV_0x200 (0x200)
// Messages sent to CAM (bus 2):
//   TCS (0x175), MDPS (0xEA), STEERING_WHEEL (0x2AF), CRUISE_BUTTONS (0x1CF)
#define HYUNDAI_CANFD_ADRV_CONTROL_TX_MSGS \
  HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)                    \
  HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)               \
  {0x160, 0, 16, .check_relay = false},  /* ADRV_0x160 */         \
  {0x161, 0, 32, .check_relay = false},  /* ADRV_0x161 */         \
  {0x162, 0, 32, .check_relay = false},  /* ADRV_0x162 */         \
  {0x1EA, 0, 32, .check_relay = false},  /* ADRV_0x1ea */         \
  {0x200, 0,  8, .check_relay = false},  /* ADRV_0x200 */         \
  {0x175, 2, 24, .check_relay = false},  /* TCS to CAM */         \
  {0xEA,  2, 24, .check_relay = false},  /* MDPS to CAM */        \
  {0x2AF, 2,  8, .check_relay = false},  /* STEERING_WHEEL */     \
  {0x1CF, 2,  8, .check_relay = false},  /* CRUISE_BUTTONS */     \

```

NOTE: Bus numbers and data lengths MUST be validated against the validation matrix from Task 1. The above assumes non-LKA HDA2 mapping (ECAN=0, CAM=2).

- [ ] **Step 2: Add ADRV control init path**

In `hyundai_canfd_init()`, add a new branch for ADRV control. The ADRV flag needs to be parsed from param:

```c
  const uint16_t HYUNDAI_PARAM_CANFD_ADRV_CONTROL = 1024;
  bool hyundai_canfd_adrv_control = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ADRV_CONTROL);
```

Then in the longitudinal section, add a branch before the existing LKA/LFA checks:

```c
  if (hyundai_longitudinal) {
    if (hyundai_canfd_adrv_control) {
      // ADRV control: no ECU disable, intercept ADAS messages
      static RxCheck hyundai_canfd_adrv_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)  // or STD_BUTTONS based on car
      };
      static CanMsg hyundai_canfd_adrv_tx_msgs[] = {
        HYUNDAI_CANFD_ADRV_CONTROL_TX_MSGS
      };

      if (hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_adrv_rx_checks, ret);
      } else {
        // add std buttons variant
        static RxCheck hyundai_canfd_adrv_std_rx_checks[] = {
          HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        };
        SET_RX_CHECKS(hyundai_canfd_adrv_std_rx_checks, ret);
      }
      SET_TX_MSGS(hyundai_canfd_adrv_tx_msgs, ret);

    } else if (hyundai_canfd_lka_steering) {
```

- [ ] **Step 3: Skip UDS tester present check for ADRV**

In `hyundai_canfd_tx_hook()`, the UDS check at line ~188 blocks non-tester-present messages to diagnostic addresses. ADRV control doesn't send UDS messages, so this should be OK. Verify no conflict.

- [ ] **Step 4: Commit**

```bash
git add opendbc_repo/opendbc/safety/modes/hyundai_canfd.h
git commit -m "feat(safety): add ADRV control TX whitelist for Hyundai CAN-FD"
```

---

### Task 6: ADRV CarState — Message Parsing

**Files:**
- Modify: `opendbc_repo/opendbc/car/hyundai/carstate.py`

- [ ] **Step 1: Add ADRV state variables in __init__**

After `self.cruise_info = {}` (~line 66), add:

```python
    # ADRV control state
    self.adrv_control = False  # set from CP in update
    self.adrv_161_info = None
    self.adrv_160_info = None
    self.adrv_162_info = None
    self.adrv_1ea_info = None
    self.adrv_200_info = None
    self.mdps_info = {}
    self.steer_touch_info = None
    self.tcs_info_373 = None
    self.lfa_info = None
    self.lfahda_cluster_info = None
    self.cruise_buttons_msg = None
    self.MainMode_ACC = False
    self.ACCMode = 0
    self.LFA_ICON = 0
```

- [ ] **Step 2: Add ADRV message parsing in update_canfd**

After the existing cruise state block (~line 283), before the blinker parsing, add an ADRV-specific block:

```python
    # ADRV control message parsing
    adrv_control = bool(self.CP.safetyConfigs[-1].safetyParam & 1024)  # CANFD_ADRV_CONTROL
    if adrv_control:
      cp_adrv = cp_cam  # ADRV messages come from CAM bus
      self.cruise_info = copy.copy(cp_adrv.vl["SCC_CONTROL"])
      self.MainMode_ACC = cp_adrv.vl["SCC_CONTROL"]["MainMode_ACC"] == 1
      self.ACCMode = cp_adrv.vl["SCC_CONTROL"]["ACCMode"]
      self.lfa_info = copy.copy(cp_adrv.vl["LFA"])
      self.lfahda_cluster_info = copy.copy(cp_adrv.vl["LFAHDA_CLUSTER"])
      self.LFA_ICON = cp_adrv.vl["LFAHDA_CLUSTER"].get("HDA_LFA_SymSta", 0)
      self.adrv_161_info = copy.copy(cp_adrv.vl["ADRV_0x161"])
      self.adrv_160_info = copy.copy(cp_adrv.vl["ADRV_0x160"])
      self.adrv_162_info = copy.copy(cp_adrv.vl["ADRV_0x162"])
      self.adrv_1ea_info = copy.copy(cp_adrv.vl["ADRV_0x1ea"])
      self.adrv_200_info = copy.copy(cp_adrv.vl["ADRV_0x200"])
      self.mdps_info = copy.copy(cp.vl["MDPS"])
      self.tcs_info_373 = copy.copy(cp.vl["TCS"])
      self.cruise_buttons_msg = copy.copy(cp.vl[self.cruise_btns_msg_canfd])
      if hasattr(cp_adrv.vl, "STEERING_WHEEL"):
        self.steer_touch_info = copy.copy(cp_adrv.vl.get("STEERING_WHEEL", {}))

      # Override cruise state for ADRV path
      ret.cruiseState.enabled = self.ACCMode in (1, 2)
      ret.cruiseState.standstill = cp_adrv.vl["SCC_CONTROL"]["CRUISE_STANDSTILL"] == 1
      ret.cruiseState.speed = cp_adrv.vl["SCC_CONTROL"]["VSetDis"] * speed_factor
```

- [ ] **Step 3: Register ADRV messages in CAN parser**

In `get_can_parsers_canfd()` (~line 320), add ADRV messages to the CAM bus parser when adrvControl is active:

```python
  def get_can_parsers_canfd(self, CP):
    msgs = []
    cam_msgs = []
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      msgs += [("CRUISE_BUTTONS", 1)]

    # ADRV control: parse messages from CAM bus
    adrv_control = bool(CP.safetyConfigs[-1].safetyParam & 1024)
    if adrv_control:
      cam_msgs += [
        ("SCC_CONTROL", 50),
        ("LFA", 100),
        ("LFAHDA_CLUSTER", 20),
        ("ADRV_0x160", 50),
        ("ADRV_0x161", 20),
        ("ADRV_0x162", 20),
        ("ADRV_0x1ea", 20),
        ("ADRV_0x200", 20),
      ]

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CanBus(CP).ECAN),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_msgs, CanBus(CP).CAM),
    }
```

- [ ] **Step 4: Commit**

```bash
git add opendbc_repo/opendbc/car/hyundai/carstate.py
git commit -m "feat(hyundai): add ADRV message parsing in carstate for GV80 2021"
```

---

## Chunk 3: Message Creation Functions (Tasks 7-9)

### Task 7: DBC Signal Verification

**Files:**
- Read: `opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc`
- Possibly modify if signals are missing

- [ ] **Step 1: Check all required ADRV message definitions exist in DBC**

Search for: ADRV_0x160, ADRV_0x161, ADRV_0x162, ADRV_0x1ea, ADRV_0x200, TCS, STEERING_WHEEL, MDPS, LFA, SCC_CONTROL, LFAHDA_CLUSTER, CRUISE_BUTTONS

- [ ] **Step 2: Verify signal names match kisapilot references**

For ADRV_0x161: ALERTS_1, ALERTS_2, ALERTS_3, ALERTS_5, SETSPEED, SETSPEED_HUD, vSetDis, DISTANCE, DISTANCE_LEAD, DISTANCE_CAR, etc.
For STEERING_WHEEL: TOUCH_STAT, TOUCH1, TOUCH2, COUNTER_, CHECKSUM_, TOUCH_DETECT
For TCS: DriverBraking, DriverBrakingLowSens, ACC_REQ, NEW_SIGNAL_1
For SCC_CONTROL: ACCMode, MainMode_ACC, StopReq, aReqValue, aReqRaw, VSetDis, JerkLowerLimit, JerkUpperLimit, DISTANCE_SETTING, NSCCOper, NSCCOnOff, HUD_LEAD_INFO, TARGET_DISTANCE, InfoDisplay, TakeOverReq, SysFailState, DriverAlert, etc.

- [ ] **Step 3: Add any missing signal definitions from kisapilot's DBC**

If kisapilot has additional signals, fetch their DBC and port the missing definitions. Only add new signals — don't modify existing ones.

- [ ] **Step 4: Commit if DBC was modified**

```bash
git add opendbc_repo/opendbc/dbc/hyundai_canfd_generated.dbc
git commit -m "feat(dbc): add missing ADRV signal definitions for GV80 2021"
```

---

### Task 8: Core Message Creation Functions

**Files:**
- Modify: `opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py`

- [ ] **Step 1: Add hyundai_crc8 checksum function**

At the top of the file, after imports:

```python
def hyundai_crc8(data: bytes) -> int:
  poly = 0x2F
  crc = 0xFF
  for byte in data:
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ 0xFF
```

- [ ] **Step 2: Add create_steering_messages_adrv**

```python
def create_steering_messages_adrv(packer, CP, CAN, lat_active, apply_torque, CS, frame):
  ret = []

  # Spoof MDPS to CAM bus
  values = copy.copy(CS.mdps_info)
  if CS.lfa_info is not None:
    values["LKA_ACTIVE"] = 1 if CS.lfa_info.get("STEER_REQ") == 1 else 0
  if frame % 1000 < 40:
    values["STEERING_COL_TORQUE"] += 220
  ret.append(packer.make_can_msg("MDPS", CAN.CAM, values))

  # Steering wheel touch spoof during engagement
  if frame % 10 == 0 and CS.steer_touch_info is not None:
    values = copy.copy(CS.steer_touch_info)
    if frame % 1000 < 40:
      from random import randint
      values["TOUCH_DETECT"] = 3
      values["TOUCH1"] = 50
      values["TOUCH2"] = 50
      values["CHECKSUM_"] = 0
      dat = packer.make_can_msg("STEERING_WHEEL", 0, values)[1]
      values["CHECKSUM_"] = hyundai_crc8(dat[1:8])
    ret.append(packer.make_can_msg("STEERING_WHEEL", CAN.CAM, values))

  # LFA steering command
  emergency_steering = False
  if CS.adrv_161_info is not None:
    emergency_steering = CS.adrv_161_info.get("ALERTS_1", 0) in [11, 12, 13, 14, 15, 21, 22, 23, 24, 25, 26]

  if emergency_steering and CS.lfa_info is not None:
    values = copy.copy(CS.lfa_info)
  else:
    values = {
      "LKA_MODE": 2,
      "LKA_ICON": 2 if lat_active else 1,
      "TORQUE_REQUEST": apply_torque,
      "STEER_REQ": 1 if lat_active else 0,
      "HAS_LANE_SAFETY": 0,
      "DAMP_FACTOR": 0 if lat_active else 100,
    }
  ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))

  return ret
```

- [ ] **Step 3: Add create_steering_wheel (standalone touch spoof)**

```python
def create_steering_wheel(packer, CP, CAN, cs_wheel_info):
  from random import randint
  values = copy.copy(cs_wheel_info)
  values["TOUCH_STAT"] = 3
  values["TOUCH1"] = randint(35, 50)
  values["TOUCH2"] = randint(35, 50)
  values["COUNTER_"] = (values.get("COUNTER_", 0) + 1) % 0x10
  bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_LKA_STEERING else CAN.CAM
  values["CHECKSUM_"] = 0
  dat = packer.make_can_msg("STEERING_WHEEL", bus, values)[1]
  values["CHECKSUM_"] = hyundai_crc8(dat[1:8])
  return packer.make_can_msg("STEERING_WHEEL", bus, values)
```

- [ ] **Step 4: Add create_acc_control_scc_adrv**

```python
def create_acc_control_scc_adrv(packer, CAN, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control, jerk_u, jerk_l, CS):
  jerk = 5
  jn = jerk / 50
  if not enabled or gas_override:
    a_val, a_raw = 0, 0
  else:
    a_raw = accel
    a_val = np.clip(accel, accel_last - jn, accel_last + jn)

  values = copy.copy(CS.cruise_info)
  values["ACCMode"] = 0 if not enabled else (2 if gas_override else 1)
  values["MainMode_ACC"] = 1
  values["StopReq"] = 1 if stopping else 0
  values["aReqValue"] = a_val
  values["aReqRaw"] = a_raw
  values["VSetDis"] = set_speed
  values["JerkLowerLimit"] = jerk_l if enabled else 1
  values["JerkUpperLimit"] = 2.0 if stopping else jerk_u
  values["DISTANCE_SETTING"] = hud_control.leadDistanceBars
  values["NSCCOper"] = 1 if enabled else 0
  values["NSCCOnOff"] = 2
  values["DriveMode"] = 0
  values["DriverAlert"] = 0
  values["TakeOverReq"] = 0
  values["SysFailState"] = 0
  values["TARGET_DISTANCE"] = CS.out.vEgo * 1.0 + 4.0 if hasattr(CS, 'out') else 4.0

  hud_lead_info = 0
  if hud_control.leadVisible:
    hud_lead_info = 1 if values.get("ACC_ObjRelSpd", 0) > 0 else 2
  values["HUD_LEAD_INFO"] = hud_lead_info

  if values.get("InfoDisplay") != 5:
    values["InfoDisplay"] = 4 if stopping else 0

  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)
```

- [ ] **Step 5: Add create_tcs_messages**

```python
def create_tcs_messages(packer, CAN, CS):
  ret = []
  if CS.tcs_info_373 is not None:
    values = copy.copy(CS.tcs_info_373)
    values["DriverBraking"] = 0
    values["DriverBrakingLowSens"] = 0
    values["NEW_SIGNAL_1"] = 0 if values.get("ACC_REQ") == 1 else 1
    ret.append(packer.make_can_msg("TCS", CAN.CAM, values))
  return ret
```

- [ ] **Step 6: Commit**

```bash
git add opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py
git commit -m "feat(hyundai): add ADRV message creation functions for longitudinal control"
```

---

### Task 9: HUD & Cluster Messages (create_ccnc_messages)

**Files:**
- Modify: `opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py`

- [ ] **Step 1: Add create_ccnc_messages**

This is the largest function (~100 lines). Add it after the other ADRV functions:

```python
def create_ccnc_messages(packer, CAN, frame, CC, CS, hud_control):
  ret = []

  if frame % 2 == 0:
    # Clear LFA fault
    if CS.adrv_160_info is not None:
      values = copy.copy(CS.adrv_160_info)
      values["LFA_FAULT"] = 0
      ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))

    # Button engagement: auto-engage ACC/LFA when openpilot enables
    if CS.cruise_buttons_msg is not None:
      values = copy.copy(CS.cruise_buttons_msg)
      if CS.lfahda_cluster_info and CS.lfahda_cluster_info.get("HDA_LFA_SymSta") == 0 and 0 < frame % 200 < 12:
        values["LFA_BTN"] = 1
      if CC.enabled and CS.MainMode_ACC:
        if CS.ACCMode in (0, 4) and 10 < frame % 200 < 22:
          values["CRUISE_BUTTONS"] = 2  # SET_DECEL to engage
      elif CC.enabled and not CS.MainMode_ACC and 10 < frame % 200 <= 16:
        values["ADAPTIVE_CRUISE_MAIN_BTN"] = 1
      ret.append(packer.make_can_msg(CS.cruise_btns_msg_canfd, CAN.CAM, values))

  if frame % 5 == 0:
    # HUD cluster (ADRV_0x161)
    if CS.adrv_161_info is not None:
      from opendbc.car.common.conversions import Conversions as CV
      values = copy.copy(CS.adrv_161_info)

      main_enabled = CS.out.cruiseState.available if hasattr(CS, 'out') else False
      cruise_enabled = CC.enabled
      lat_active = CC.latActive

      values["SETSPEED"] = (3 if cruise_enabled else 1) if main_enabled else 0
      values["SETSPEED_HUD"] = (3 if cruise_enabled else 1) if main_enabled else 0
      set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)
      values["vSetDis"] = int(set_speed_in_units + 0.5)
      values["DISTANCE"] = hud_control.leadDistanceBars
      values["DISTANCE_LEAD"] = 2 if cruise_enabled and hud_control.leadVisible else 1 if main_enabled and hud_control.leadVisible else 0
      values["DISTANCE_CAR"] = 2 if cruise_enabled else 1 if main_enabled else 0
      values["HDA_ICON"] = 2 if cruise_enabled else 1 if main_enabled else 0
      values["LFA_ICON"] = 2 if lat_active else 1 if main_enabled else 0

      # Suppress nuisance alerts
      if values.get("ALERTS_2", 0) in [1, 2, 5, 10, 21, 22]:
        values["ALERTS_2"] = 0
      if values.get("ALERTS_3", 0) in [3, 4, 13, 17, 19, 26, 7, 8, 9, 10]:
        values["ALERTS_3"] = 0
      if values.get("ALERTS_5", 0) in [1, 2, 4, 5, 11]:
        values["ALERTS_5"] = 0

      # Lane lines
      values["LANELINE_LEFT"] = 2 if hud_control.leftLaneVisible else 0
      values["LANELINE_RIGHT"] = 2 if hud_control.rightLaneVisible else 0

      ret.append(packer.make_can_msg("ADRV_0x161", CAN.ECAN, values))

    # Side vehicle detection (ADRV_0x1ea)
    if CS.adrv_1ea_info is not None:
      values = copy.copy(CS.adrv_1ea_info)
      ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

    # Lead vehicle tracking (ADRV_0x162)
    if CS.adrv_162_info is not None:
      values = copy.copy(CS.adrv_162_info)
      ret.append(packer.make_can_msg("ADRV_0x162", CAN.ECAN, values))

    # Cruise params passthrough (ADRV_0x200)
    if CS.adrv_200_info is not None:
      values = copy.copy(CS.adrv_200_info)
      ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values))

  return ret
```

- [ ] **Step 2: Commit**

```bash
git add opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py
git commit -m "feat(hyundai): add CCNC cluster/HUD messages for ADRV control"
```

---

## Chunk 4: CarController & Comfort Features (Tasks 10-13)

### Task 10: HyundaiJerk Class & CarController ADRV Branch

**Files:**
- Modify: `opendbc_repo/opendbc/car/hyundai/carcontroller.py`

- [ ] **Step 1: Add HyundaiJerk class**

At the bottom of the file (or in a new section before `CarController`):

```python
class HyundaiJerk:
  def __init__(self):
    self.jerk_u = 0.5
    self.jerk_l = 1.0

  def make_jerk(self, CP, CS, accel, actuators):
    jerk_max = 5.0
    if actuators.longControlState == LongCtrlState.stopping:
      jerk = 0.25 - getattr(CS.out, 'aEgo', 0)
    elif actuators.longControlState == LongCtrlState.pid:
      jerk = getattr(actuators, 'jerk', 0.0)
    else:
      jerk = 0.0

    if actuators.longControlState == LongCtrlState.off:
      self.jerk_u = jerk_max
      self.jerk_l = jerk_max
    elif CP.flags & HyundaiFlags.CANFD:
      self.jerk_u = min(max(0.5, jerk * 2.0), jerk_max)
      self.jerk_l = min(max(1.0, -jerk * 4.0), jerk_max)
```

- [ ] **Step 2: Initialize ADRV state in CarController.__init__**

After `self.last_button_frame = 0` (~line 68):

```python
    # ADRV control state
    self.adrv_control = bool(CP.safetyConfigs[-1].safetyParam & 1024)  # CANFD_ADRV_CONTROL
    self.hyundai_jerk = HyundaiJerk()
    self.MainMode_ACC_trigger = -200
    self.LFA_trigger = -200
    # Cut-in detection
    self.cut_in_run_timer = 0
    self.last_lead_distance = 0
    # Resume from stop
    self.standstill_status = False
    self.standstill_res_button = False
```

- [ ] **Step 3: Add ADRV branch in create_canfd_msgs**

In `create_canfd_msgs()`, add a new branch at the top for ADRV control:

```python
  def create_canfd_msgs(self, apply_steer_req, apply_torque, set_speed_in_units, accel, stopping, hud_control, CS, CC):
    can_sends = []

    lka_steering = self.CP.flags & HyundaiFlags.CANFD_LKA_STEERING
    lka_steering_long = lka_steering and self.CP.openpilotLongitudinalControl

    if self.adrv_control:
      # ADRV control path — intercept and modify ADAS messages
      can_sends.extend(hyundaicanfd.create_steering_messages_adrv(
        self.packer, self.CP, self.CAN, CC.latActive, apply_torque, CS, self.frame))

      # Capacitive steering wheel touch spoof
      if self.frame % 10 == 0 and hasattr(CS, 'steer_touch_info') and CS.steer_touch_info is not None:
        can_sends.append(hyundaicanfd.create_steering_wheel(self.packer, self.CP, self.CAN, CS.steer_touch_info))

      # HUD cluster and button engagement
      can_sends.extend(hyundaicanfd.create_ccnc_messages(
        self.packer, self.CAN, self.frame, CC, CS, hud_control))

      # Jerk computation
      self.hyundai_jerk.make_jerk(self.CP, CS, accel, CC.actuators)

      # Longitudinal control
      if self.frame % 2 == 0:
        can_sends.append(hyundaicanfd.create_acc_control_scc_adrv(
          self.packer, self.CAN, CC.enabled, self.accel_last, accel, stopping,
          CC.cruiseControl.override, set_speed_in_units, hud_control,
          self.hyundai_jerk.jerk_u, self.hyundai_jerk.jerk_l, CS))
        can_sends.extend(hyundaicanfd.create_tcs_messages(self.packer, self.CAN, CS))
        self.accel_last = accel

      # Blinkers
      if self.CP.flags & HyundaiFlags.ENABLE_BLINKERS:
        can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, CC.leftBlinker, CC.rightBlinker))

      return can_sends

    # ... existing code unchanged below ...
    # steering control
    can_sends.extend(hyundaicanfd.create_steering_messages(...))
```

- [ ] **Step 4: Skip tester present for ADRV**

In the `update()` method, the tester present block (~line 108) needs to skip ADRV:

```python
    if self.frame % 100 == 0 and not ((self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC) or self.ESCC.enabled or self.adrv_control) and \
            self.CP.openpilotLongitudinalControl:
```

- [ ] **Step 5: Commit**

```bash
git add opendbc_repo/opendbc/car/hyundai/carcontroller.py
git commit -m "feat(hyundai): add ADRV control branch in carcontroller with jerk tuning"
```

---

### Task 11: Cut-In Detection

**Files:**
- Modify: `opendbc_repo/opendbc/car/hyundai/carcontroller.py`

- [ ] **Step 1: Add cut-in detection logic in the ADRV branch**

Within the ADRV control section of `create_canfd_msgs`, before longitudinal control:

```python
      # Cut-in detection
      if hasattr(CS, 'out') and hasattr(CS.out, 'radarState'):
        lead = getattr(CS.out.radarState, 'leadOne', None)
        if lead and lead.status:
          lead_dist = lead.dRel
          lead_vrel = lead.vRel
          # Rapid lead distance decrease with negative relative speed = cut-in
          if self.last_lead_distance > 0 and lead_dist < self.last_lead_distance - 1.0 and lead_vrel < -1.0:
            self.cut_in_run_timer = 100  # ~1 second at 100Hz
          self.last_lead_distance = lead_dist
        else:
          self.last_lead_distance = 0

      if self.cut_in_run_timer > 0:
        self.cut_in_run_timer -= 1
        # During cut-in: reduce jerk limits for smoother response
        self.hyundai_jerk.jerk_u = min(self.hyundai_jerk.jerk_u, 1.0)
```

NOTE: The exact lead data access depends on sunnypilot's interface. Check `LeadDataCarController` for the correct API. The lead data may be available through `self.lead_data` from the mixin.

- [ ] **Step 2: Commit**

```bash
git add opendbc_repo/opendbc/car/hyundai/carcontroller.py
git commit -m "feat(hyundai): add cut-in detection for ADRV control"
```

---

### Task 12: Resume From Stop

**Files:**
- Modify: `opendbc_repo/opendbc/car/hyundai/carcontroller.py`

- [ ] **Step 1: Add resume-from-stop logic in ADRV branch**

Within the ADRV control section, after longitudinal control:

```python
      # Resume from stop
      if hasattr(CS, 'out'):
        standstill = CS.out.cruiseState.standstill and CS.out.vEgo <= 0.3
        if standstill and hasattr(self, 'lead_data') and self.lead_data.lead_distance > 0:
          if self.last_lead_distance == 0 or self.last_lead_distance > self.lead_data.lead_distance:
            self.last_lead_distance = self.lead_data.lead_distance
            self.standstill_status = True
          elif self.standstill_status and abs(self.lead_data.lead_distance - self.last_lead_distance) >= 0.1:
            # Lead pulled away, send resume
            self.standstill_res_button = True
        elif not standstill:
          self.standstill_status = False
          self.standstill_res_button = False
          self.last_lead_distance = 0
```

The resume button press is handled in `create_ccnc_messages` via the button engagement logic.

- [ ] **Step 2: Commit**

```bash
git add opendbc_repo/opendbc/car/hyundai/carcontroller.py
git commit -m "feat(hyundai): add resume-from-stop for ADRV control"
```

---

### Task 13: Radar Track Enabling & UI Toggle

**Files:**
- Read: `opendbc_repo/opendbc/sunnypilot/car/hyundai/enable_radar_tracks.py`
- Modify: `opendbc_repo/opendbc/car/hyundai/interface.py`
- Modify: `common/params_keys.h`
- Modify: `sunnypilot/selfdrive/car/interfaces.py`
- Modify: `selfdrive/ui/mici/layouts/settings/toggles.py`

- [ ] **Step 1: Check if enable_radar_tracks already exists**

Sunnypilot already has `opendbc_repo/opendbc/sunnypilot/car/hyundai/enable_radar_tracks.py`. Read it and check if it's wired up. If so, we just need the UI toggle.

- [ ] **Step 2: Add HyundaiRadar param**

In `common/params_keys.h`, add after `HyundaiLongitudinalTuning`:
```cpp
    {"HyundaiRadar", {PERSISTENT | BACKUP, INT, "0"}},
```

In `sunnypilot/selfdrive/car/interfaces.py`, add to the hyundai keys list:
```python
    "HyundaiRadar",
```

- [ ] **Step 3: Wire radar tracks to init()**

In `interface.py` init(), add after the ADRV/blinker disable logic:

```python
    # Radar track enabling
    from openpilot.common.params import Params
    if Params().get_int("HyundaiRadar") > 0:
      from opendbc.sunnypilot.car.hyundai.enable_radar_tracks import enable_radar_tracks
      enable_radar_tracks(CP, can_recv, can_send)
```

- [ ] **Step 4: Add mici toggle**

In `selfdrive/ui/mici/layouts/settings/toggles.py`, add the toggle widget and register it. Follow the existing pattern for `HyundaiLongitudinalTuning`.

- [ ] **Step 5: Commit**

```bash
git add common/params_keys.h sunnypilot/selfdrive/car/interfaces.py \
        selfdrive/ui/mici/layouts/settings/toggles.py \
        opendbc_repo/opendbc/car/hyundai/interface.py
git commit -m "feat(hyundai): add radar track enabling with mici UI toggle"
```

---

## Chunk 5: Integration & Verification (Task 14)

### Task 14: Integration Verification

- [ ] **Step 1: Verify build compiles**

```bash
cd /home/matt/carport/sunnykisa && scons -j$(nproc) 2>&1 | tail -20
```

Fix any compilation errors.

- [ ] **Step 2: Cross-reference all message IDs against validation matrix**

Go through every `make_can_msg` call in the ADRV code path and verify:
- Message ID matches validation matrix
- Bus number matches validation matrix
- Data length matches what the DBC expects

- [ ] **Step 3: Run existing Hyundai tests**

```bash
cd /home/matt/carport/sunnykisa && python -m pytest opendbc_repo/opendbc/car/hyundai/tests/ -v 2>&1 | tail -30
```

All existing tests must still pass (we haven't changed behavior for other cars).

- [ ] **Step 4: Run panda safety tests**

```bash
cd /home/matt/carport/sunnykisa && python -m pytest opendbc_repo/opendbc/safety/tests/ -v -k hyundai 2>&1 | tail -30
```

- [ ] **Step 5: Final commit with all fixups**

```bash
git add -A
git commit -m "fix: integration fixes for GV80 2021 ADRV control"
```
