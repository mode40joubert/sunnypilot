# CAN Message Validation Matrix — Genesis GV80 2021 3.5T Prestige

Data sources: `candata.csv`, `candata2.csv`, `candata3.csv` (~1.6M frames, 301.7s duration)

## Bus Architecture

| Bus | Role | Unique Messages | Notes |
|-----|------|-----------------|-------|
| 0 | ACAN | 89 | LKAS (0x50 at 25Hz), Mando radar (0x210-0x21f at 20Hz), CAM vision (0x2a2-0x2a4 at 5Hz) |
| 1 | ECAN | 91 | All control messages: MDPS, LFA, TCS, SCC_CONTROL, CRUISE_BUTTONS, ADRV_* |
| 2 | CAM | 152 | Camera: LKAS (0x50 at 100Hz), vision (0x180-0x1b9 at 33Hz), diagnostic (0x7xx) |
| 128+ | Internal | — | Panda internal bus mapping (mirrored) |

**Bus mapping**: This is an **LKA steering** HDA2 car:
- `lka_steering = True` (0x50 appears on bus 2 / CAM)
- ACAN = bus 0, ECAN = bus 1, CAM = bus 2
- For LKA steering: CanBus `_a=0, _e=1, _cam=2`

## Target Message Analysis

| Message | ID (hex) | Expected Bus | Found Bus(es) | Freq (Hz) | Data Len | Status |
|---------|----------|-------------|---------------|-----------|----------|--------|
| LKAS | 0x050 | CAM (2) | 0, 2, 128, 192 | 100.6 (bus 2) | 16 | ✅ Confirmed — LKA steering |
| LKAS_ALT | 0x110 | CAM (2) | — | — | — | ❌ NOT FOUND |
| LFA | 0x12a | ECAN (1) | 1 | 97.5 | 16 | ✅ Confirmed |
| ADRV_0x160 | 0x160 | ECAN (1) | 1 | 48.7 | 16 | ✅ Confirmed |
| ADRV_0x161 | 0x161 | ECAN (1) | — | — | — | ❌ NOT FOUND |
| ADRV_0x162 | 0x162 | ECAN (1) | — | — | — | ❌ NOT FOUND |
| TCS | 0x175 | ECAN (1) | 1 | 48.7 | 24 | ✅ Confirmed |
| SCC_CONTROL | 0x1a0 | ECAN (1) | 1, 193 | 48.7 (bus 1) | 32 | ✅ Confirmed |
| CRUISE_BUTTONS | 0x1cf | ECAN (1) | 1 | 48.7 | 8 | ✅ Confirmed |
| LFAHDA_CLUSTER | 0x1e0 | ECAN (1) | 1 | 19.5 | 16 | ✅ Confirmed |
| ADRV_0x1ea | 0x1ea | ECAN (1) | 1 | 19.5 | 32 | ✅ Confirmed |
| ADRV_0x200 | 0x200 | ECAN (1) | 1 | 19.5 | 8 | ✅ Confirmed |
| MDPS | 0x0ea | ECAN (1) | 1 | 97.5 | 24 | ✅ Confirmed |
| STEERING_WHEEL | 0x2af | ECAN (1) | — | — | — | ❌ NOT FOUND |
| CRUISE_BUTTONS_ALT | 0x1aa | ECAN (1) | 1 | 48.7 | 16 | ✅ Present (alt buttons) |
| CAM_0x2a4 | 0x2a4 | ACAN (0) | 0, 2 | 5.1 | 24 | ✅ LFA suppress msg |
| ADRV_0x345 | 0x345 | ECAN (1) | 1 | 4.9 | 8 | ✅ Present |

## Critical Findings

### 1. LKA Steering Car
The GV80 2021 IS an LKA steering car (`0x50 in fingerprint[CAM]`). This means:
- `lka_steering = True`
- The existing sunnypilot code path for LKA steering applies
- Kisapilot's `adrvControl` detection formula `(not lka_steering) and (0x1ea in fingerprint[cam_can])` would be **FALSE**
- Detection must be adapted: check `0x1ea in fingerprint[ECAN]` with `lka_steering = True`

### 2. Missing Messages
- **ADRV_0x161** (HUD cluster): NOT FOUND. This is the main HUD display message. May not be broadcast until ADAS is active, or may not exist on this car variant.
- **ADRV_0x162** (lead tracking overlay): NOT FOUND. Same concern.
- **STEERING_WHEEL** (0x2af): NOT FOUND. Capacitive touch spoofing cannot work without this message. The car may use a different touch detection mechanism or message ID.
- **LKAS_ALT** (0x110): NOT FOUND. Confirms this is standard LKAS (0x50), not LKAS_ALT.

### 3. adrvControl Detection Must Be Adapted
Proposed detection for GV80 2021:
```python
# LKA steering car with ADRV messages on ECAN
ret.adrvControl = lka_steering and (0x1ea in fingerprint[CAN.ECAN]) and (0x200 in fingerprint[CAN.ECAN])
```

### 4. Safety TX Bus Numbers
Since this is LKA steering (ACAN=0, ECAN=1, CAM=2):
- LKAS: bus 0 (ACAN)
- LFA: bus 1 (ECAN)
- SCC_CONTROL: bus 1 (ECAN)
- ADRV_0x160: bus 1 (ECAN)
- ADRV_0x1ea: bus 1 (ECAN)
- ADRV_0x200: bus 1 (ECAN)
- TCS: bus 1 (ECAN) — NOT bus 2/CAM as kisapilot assumes for non-LKA
- MDPS: bus 1 (ECAN)
- CRUISE_BUTTONS: bus 1 (ECAN)
- Tester present 0x730: bus 1 (ECAN) for LKA steering

### 5. Impact on Plan

| Plan Item | Impact |
|-----------|--------|
| adrvControl detection | Must adapt — LKA steering + ECAN presence |
| Capacitive touch spoof | BLOCKED — 0x2af not found, skip this feature |
| ADRV_0x161 HUD cluster | BLOCKED — not found in captures, skip or make conditional |
| ADRV_0x162 lead overlay | BLOCKED — not found, skip or make conditional |
| Safety TX whitelist | Bus numbers change — LKA steering uses ECAN=1 |
| TCS spoof bus | Must send to ECAN (1) not CAM (2) |
| MDPS spoof bus | Must send to CAM (2) — passthrough from ECAN to CAM |

### 6. Messages Available for ADRV Control (Confirmed)

Core longitudinal:
- SCC_CONTROL (0x1a0) on bus 1 — copy/modify for accel commands ✅
- TCS (0x175) on bus 1 — spoof brake state ✅
- ADRV_0x160 (0x160) on bus 1 — clear LFA fault ✅

Steering:
- LFA (0x12a) on bus 1 — steering command ✅
- LKAS (0x50) on bus 0 — existing LKA steering path works ✅

Cluster/HUD:
- LFAHDA_CLUSTER (0x1e0) on bus 1 — icons ✅
- ADRV_0x1ea (0x1ea) on bus 1 — side detection ✅
- ADRV_0x200 (0x200) on bus 1 — cruise params ✅
- ADRV_0x345 (0x345) on bus 1 — present ✅

Button engagement:
- CRUISE_BUTTONS (0x1cf) on bus 1 ✅
- CRUISE_BUTTONS_ALT (0x1aa) on bus 1 ✅
