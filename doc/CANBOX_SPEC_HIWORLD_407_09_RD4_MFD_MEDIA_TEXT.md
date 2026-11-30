# CAN Box Protocol Specification: RD4 Audio, CD Changer & RDS Radio Text
## Topic 09: Peugeot 407 RD4 Audio, Tuner, RDS Text & CD Synchronization (Hiworld Protocol)
**Document File:** `doc/CANBOX_SPEC_HIWORLD_407_09_RD4_MFD_MEDIA_TEXT.md`  
**Target Platform:** Pure C99 Embedded CAN Translator & Desktop Simulator  
**Vehicle Network:** Peugeot 407 (PSA Comfort CAN Bus @ 125 kbps, 11-bit Standard CAN2004)  
**Headunit Protocol:** Hiworld UART (`0x5A 0xA5` sync header, 38,400 baud, 8N1)  
**Authoritative Ground Truth Sources:**
- CAN Bus Data: `doc/PEUGEOT_RD4.md`
- Hiworld Android Integration: `doc/PEUGEOT_HIWORLD_RD4.md`

---

## 1. Architectural Overview & Signal Flow

In PSA CAN2004 (AEE2004) vehicles such as the Peugeot 407, the OEM **RD4 radio** (Blaupunkt/Bosch/Continental) has no internal display. It broadcasts tuner status, RDS station names, audio settings, and CD telemetry over the **PSA Comfort CAN bus (125 kbps)** to the external Multifunction Display (EMF-A/C/CT).

The CAN Box intercepts these CAN frames, caches the radio/media state, and translates them into Hiworld UART frames sent to the Android Head Unit:

---

## 2. PSA CAN Bus Ground Truth Specifications

### 2.1 Audio Source / Input Status (`0x165` — `ETAT_AUTORADIO`)
* **Period:** 50 ms  
* **DLC:** 4 bytes  
* **Payload:** `[Power_Byte, Mute_Status, (INPUT_SOURCE << 4) | SubStatus, 0x02]`

| Byte | Bit(s) | Signal | Value / Meaning |
|:---:|:---:|---|---|
| **0** | 7 | **AUDIO_POWER** | `1` = Factory radio audio output active; `0` = Audio muted or radio powered off |
| **0** | 6 | **DISPLAY_ACTIVE** | `1` = Radio display interface active (`0xC8`/`0x48`) |
| **0** | 5:0 | **STATUS** | `0x08` = Standby / sleep mode bit |
| **1** | 7:0 | **TRANSITION / MUTE** | `0xC0` / `0xD0` = Audio muted for source switching transition;<br>`0x80` = Muted / internal DSP reset;<br>`0x00` = Normal unmuted |
| **2** | 7:4 | **INPUT_SOURCE** | `0x1` = Tuner (FM/AM)<br>`0x2` = Internal CD Drive (`0x20`)<br>`0x3` = CD Changer (CDC) (`0x31`)<br>`0x4` = AUX 1 (Line-In) (`0x40`)<br>`0x5` = AUX 2 (`0x41`)<br>`0x6` = USB Media<br>`0x7` = Bluetooth Audio<br>`0x0` = Transitioning / reset |
| **2** | 3:0 | Sub-status | `0x00` or `0x01` |
| **3** | 7:0 | Constant | `0x02` or `0x00` |

#### Source Transition & Transient Reset Absorption
* **Radio OFF Baseline (`48 C0 00 00`):** When ignition is ON and RD4 radio power is OFF, RD4 continuously emits `48 C0 00 00` (bit 7 clear = audio off, bit 6 set = audio muted, bit 3 set = CAN node awake, byte 1 `0xC0` = mute flag, byte 2 `0x00` = no source). If received while radio is not actively playing (`power_status == 0` or `source_mode == 0xFF`), this is decoded as radio OFF (`power_status = 0`, `source_mode = 0xFF`). CAN volume reset frames (`0x1A5 [1] 00`) are ignored while `power_status == 0`.
* **Transition Mute (`48 C0` / `48 D0`):** During source changes (e.g. Tuner $\to$ CD $\to$ AUX) while radio was actively playing, RD4 clears bit 7 (`0x48`) while byte 1 indicates transition status (`0xC0` or `0xD0`). The firmware flags this as `power_status = 3` (transition in progress) and retains the current media source for up to 10 consecutive frames (~1000 ms). If source `0x00` persists beyond 1000 ms, the transition times out and switches cleanly to radio OFF (`power_status = 0`).
* **Transient Brownout / Watchdog Reboot (`00 00 00 00`):** When mechanical components spin up (e.g. CD deck motor), transient voltage dips may trigger an RD4 internal watchdog reset (`CAN 0x5E0`). During the ~500 ms reboot, RD4 emits `00 00 00 00`. The firmware safely ignores `0x00` boot frames, preventing state desynchronization.
* **Power-Down Suppression:** `can_router.c` suppresses serial `0x84 FF` broadcast when `power_status == 3`, preventing the Android Head Unit from killing the media player app.

---

### 2.2 FM/AM Tuner Status & Frequency (`0x225` — `ETAT_TUNER`)
* **Period:** 100 ms  
* **DLC:** 5 to 8 bytes  

| Byte | Bit(s) | Signal | Description |
|:---:|:---:|---|---|
| **0** | 7 | **LIST** | `1` = Station list mode active |
| **0** | 6 | **SCAN** | `1` = Scan tuning active |
| **0** | 5 | **RDS** | `1` = RDS subcarrier lock valid |
| **0** | 4 | **PTY** | `1` = Program Type (PTY) standby active |
| **0** | 3 | **TUN** | `1` = Tuner actively seeking/tuning |
| **0** | 2 | **TA** | `1` = Traffic Announcement priority active |
| **0** | 1:0 | **TUNDIR** | `0` = None, `1` = Seek Up, `2` = Seek Down |
| **1** | 7:0 | **MEMORY** | Preset station number: `0` = Manual tuning, `1`..`6` = Preset slot |
| **2** | 7:0 | **BAND** | `0x10` / `0x90` = FM Band 1<br>`0x20` / `0xA0` = FM Band 2<br>`0x40` / `0xC0` = FM Auto-Store (AST)<br>`0x50` / `0xD0` = AM (Medium Wave) |
| **3..4** | 15:0 | **FREQUENCY** | Raw uint16 big-endian:<br>$$\text{Frequency (MHz)} = (\text{raw} \times 0.05) + 50.0$$ |

---

### 2.3 RDS Station Name (`0x2A5` — `NOM_STATION`)
* **Period:** 100 ms (or event-driven on RDS PS decode)  
* **DLC:** 8 bytes  
* **Payload:** 8 ASCII characters carrying the RDS Program Service (PS) name (e.g. `"RMF FM  "`, `"RADIO 1 "`). Left-aligned and padded with trailing spaces (`0x20`) or null bytes (`0x00`).

---

### 2.4 RDS Dynamic RadioText Multi-Frame (`0x0A4` — `TEXTE_RADIO`)
* **Period:** Event-driven multi-frame stream (~100–500 ms)  
* **DLC:** 8 bytes per CAN frame  
* **Transport:** Segmented using ISO 15765-2 (ISO-TP):
  - **Single Frame (SF):** `data[0] = 0x0N` ($N \le 7$ characters).
  - **First Frame (FF):** `data[0..1] = 0x1H 0xLL` ($12$-bit total length, payload in `data[2..7]`).
  - **Consecutive Frame (CF):** `data[0] = 0x2N` (Sequence counter $N = 1 \dots 15$, payload in `data[1..7]`).
* **Control Prefix:** Observed real captures on Peugeot 407 show an internal 4-byte prefix (`10 00 00 00`) prepended to the actual ASCII/UTF-8 text payload. The reassembly engine must strip this prefix when present to obtain the raw text.

---

### 2.5 CD Changer Status & Telemetry (`0x3A6` — `CDC_STATUS`)
* **Period:** 500 ms (or event-driven on track/time change)  
* **DLC:** 8 bytes  
* **Ground Truth Codebase Definition:** (`src/profiles/peugeot_407.c:1178` & `test/test_protocol_parser/test_peugeot_407.c:1152`)

| Byte | Bit(s) | Signal | Values / Description |
|:---:|:---:|---|---|
| **0** | 7:0 | Reserved | `0x00` |
| **1** | 7:0 | **DISC_SLOT** | Active disc slot: `1`..`6` (`0` = No disc / Slot empty) |
| **2** | 7:0 | **TRACK_NUM** | Current track number: `1`..`99` |
| **3** | 7:0 | **TOTAL_TRACKS**| Total tracks on active disc: `1`..`99` |
| **4** | 7:0 | **ELAPSED_MIN** | Track elapsed minutes: `0`..`59` |
| **5** | 7:0 | **ELAPSED_SEC** | Track elapsed seconds: `0`..`59` |
| **6** | 7:0 | **PLAY_FLAGS**  | Playback mode flags (`0x01` = Random / RND, `0x02` = Scan, `0x04` = Repeat / RPT) |
| **7** | 7:0 | Reserved | `0x00` |

---

### 2.6 Radio Volume (`0x1A5` — `VOLUME_RADIO`)
* **Period:** 100 ms (or event-driven on knob turn / stalk command)  
* **DLC:** 1 byte  
* `data[0][7:5]`: `VOLFLAG` (`0xE0` = Stable/idle; `0x00` = Changing, triggers on-screen volume pop-up).  
* `data[0][4:0]`: `VOLUME` ($0 \dots 30$).

---

### 2.7 Audio Tone Settings & Equalizer (`0x1E5` — `REGLAGES_SON`)
* **Period:** 100 ms  
* **DLC:** 7 bytes  
* `data[0]`: Balance (Bit 7: Active menu, Bits 6:0: Level `0x3F` Center, range -9..+9, `> 0x3F` = Right, `< 0x3F` = Left)  
* `data[1]`: Fader (Bit 7: Active menu, Bits 6:0: Level `0x3F` Center, range -9..+9, `> 0x3F` = Front, `< 0x3F` = Rear, e.g. `0x46` = Front +7)  
* `data[2]`: Bass (Bit 7: Active menu, Bits 6:0: Level `0x3F` Flat, range -9..+9, e.g. `0x48` = +9)  
* `data[3]`: Reserved / Neutral (Typically `0x3F`)  
* `data[4]`: Treble (Bit 7: Active menu, Bits 6:0: Level `0x3F` Flat, range -9..+9, e.g. `0x48` = +9)  
* `data[5]`: Loudness & Auto-Volume (Bit 6: Loudness ON/OFF, Bits 2:0: Auto-Volume level)  
* `data[6]`: Equalizer Ambiance Preset (`0x03` Flat, `0x07` Classic, `0x0B` Jazz, `0x0F` Pop, `0x13` Vocal, `0x17` Techno)

---

## 3. Hiworld UART Protocol Specifications

All Hiworld packets use the standard framing:
```
[0x5A] [0xA5] [LEN] [CMD] [DATA_0 .. DATA_(LEN-1)] [CHECKSUM]
```
Where checksum is calculated as:
$$\text{Checksum} = \left(\text{LEN} + \text{CMD} + \sum_{i=0}^{\text{LEN}-1} \text{DATA}_i - 1\right) \pmod{256}$$

---

### 3.1 RD4 Radio & Tuner Status Frame (`Cmd 0x84` — `CarRadioState`)
* **Command ID:** `0x84` (`-0x7ct` in signed byte)  
* **Length (`LEN`):** `0x0E` (14 bytes) for base packet, or `14 + strlen(RadioText)` for extended packet with trailing text.  
* **Minimum Wire Length:** 19 bytes ($2 \text{ sync} + 1 \text{ len} + 1 \text{ cmd} + 14 \text{ payload} + 1 \text{ csum}$).  
* **Headunit Route:** Pushes to `OriginalTuner` activity; triggers auto-switch to tuner when switching from external sources.

| Payload Byte | Field Name | Description & Value Encoding |
|:---:|---|---|
| **`Data[0]`** | **Band / Source Type** | **Radio Bands (`< 0x20`):**<br>`0x00` = FM (generic), `0x01` = FM1, `0x02` = FM2, `0x03` = FM3, `0x04` = FM-AST<br>`0x10` = AM / MW, `0x11` = AM1, `0x12` = AM2, `0x13` = AM-AST<br>*(Note: `OriginalTuner.smali` maps `0x00` $\to$ `"FM"`, `0x01` $\to$ `"FM1"`, `0x02` $\to$ `"FM2"`, `0x04` $\to$ `"FM-AST"`)*<br>**External Sources (`>= 0x20`, verified in `wc/PsaAudioRouteManager.smali`):**<br>`0x20` = Internal CD *(APK also accepts `0x21`, `0x30` as CD)*<br>`0x31` = CD Changer (CDC)<br>`0x40` = Line In (AUX 1), `0x41` = Line In (AUX 2)<br>`0xFF` = Standby / Radio Off |
| **`Data[1..2]`** | **Frequency (`uint16_le`)** | **FM:** $\text{Frequency (MHz)} \times 10$ in **Little-Endian** (`Data[1] = LSB`, `Data[2] = MSB`)<br>*(e.g., $96.0\text{ MHz} \to 960 = \mathtt{0x03C0} \to \text{Data[1]}=\mathtt{0xC0}, \text{Data[2]}=\mathtt{0x03}$)*<br>**AM:** Frequency in kHz in Little-Endian<br>**AUX / CD / OFF:** Send `0x0000`<br>*(Note: `PeugeotDataParser.smali::parseCarRadioState` explicitly calls `JavaDecodeUtil.byteArrToInt(..., isLittleEndian=true)`)* |
| **`Data[3]`** | **Preset Slot** | `0x00` = Manual tuning<br>`0x01`..`0x06` = Presets 1 to 6 |
| **`Data[4]`** | **Indicators Bitmask** | **Bit 7 (`0x80`):** `TA` (Traffic Announcement active)<br>**Bit 6 (`0x40`):** `ST` (Stereo reception)<br>**Bit 5 (`0x20`):** `RDS` (RDS lock active)<br>**Bit 4 (`0x10`):** `SCAN` (Scan tuning mode)<br>**Bit 3 (`0x08`):** `REG` (Regional program lock)<br>**Bit 2 (`0x04`):** `RDTEXT` (RadioText available)<br>**Bit 1 (`0x02`):** `AUTO.P` (Auto-store AST mode)<br>*(Note: TA indicator is stabilized against `0x225` and `0x265` frame interleaving to prevent jitter/flickering)* |
| **`Data[5]`** | **Power / Status** | `0x00` = Standby / Off<br>`0x01` = Normal Playback<br>`0x02` = Seeking / Tuning<br>`0x03` = Mute |
| **`Data[6..13]`**| **Station Name (PS)** | 8 ASCII characters of RDS Program Service name (space padded) |
| **`Data[14..N]`**| **Optional RadioText** | Variable length ASCII/UTF-8 string (up to 64 chars) from CAN `0x0A4` |

#### Frequency Conversion Formula:
Given CAN `0x225` raw frequency $R$:
$$f_{\text{MHz}} = (R \times 0.05) + 50.0$$
The Hiworld 0.1 MHz integer value is:
$$\text{Hiworld\_Freq} = f_{\text{MHz}} \times 10 = (R \times 0.5) + 500 = \frac{R}{2} + 500$$
*(Example: raw $920$ (`0x0398`) $\implies 920 / 2 + 500 = 960$ ($96.0\text{ MHz}$), packed Little-Endian as `[0xC0, 0x03]`).*

---

### 3.2 Standalone RDS RadioText Frame (`Cmd 0x86` — `RadioTextInfo`)
* **Command ID:** `0x86` (`-0x7at` in signed byte)  
* **Length (`LEN`):** Length of text payload ($1 \dots 64$ bytes).  
* **Total Wire Length:** $5 + \text{LEN}$ bytes.  
* **Headunit Route:** Decoded by `PeugeotDataParser::parseRadioText()` directly into `mRadioText` and rendered by full-width scrolling marquee `tv_radio_text` on `OriginalTuner`.  
* **Payload:** `Data[0..N]` contains raw ASCII/UTF-8 characters of song title, artist, or program announcement.

> [!NOTE]
> Dynamic RDS RadioText uses `Cmd 0x86` (`RadioTextInfo`). `Cmd 0x85` is used for the Radio Station Preset Memory List (`CarRadioPreFrequency`) when payload length $> 6$, or `SportModeInfo` when payload length $\le 6$.

---

### 3.3 CD Changer / Media State Frame (`Cmd 0x97` — `CarMediaState`)
* **Command ID:** `0x97` (`151` unsigned / `-105` signed)  
* **Length (`LEN`):** `0x0B` (11 payload bytes)  
* **Total Wire Length:** 16 bytes ($2 \text{ sync} + 1 \text{ len} + 1 \text{ cmd} + 11 \text{ payload} + 1 \text{ csum}$).  
* **Headunit Route:** Routes to `OriginalMediaPlayer` (`mCarCdPlayInfo`).

| Payload Byte | Field Name | Type | Description |
|:---:|---|:---:|---|
| **`Data[0]`** | **Active Disc Slot** | `uint8_t` | Active disc slot: `1`..`6` |
| **`Data[1]`** | **Discs Loaded Mask** | `uint8_t` | Bitmask of loaded disc slots (Bit 0 = Slot 1, ..., Bit 5 = Slot 6) |
| **`Data[2]`** | **Disc Format** | `uint8_t` | `0x00` = Audio CD, `0x01` = MP3 CD |
| **`Data[3..4]`** | **Current Track** | `uint16_le`| Current track number: `1`..`999` (`0x00FF` sentinel; `isLittleEndian=true` in `wc/PeugeotDataParser.smali::parseCarMediaState`) |
| **`Data[5]`** | **Elapsed Minutes** | `uint8_t` | `0`..`59` |
| **`Data[6]`** | **Elapsed Seconds** | `uint8_t` | `0`..`59` |
| **`Data[7]`** | **Playback Modes** | `uint8_t` | Bit 0: Repeat, Bit 1: Random, Bit 2: Intro/Scan |
| **`Data[8]`** | **Playback Status** | `uint8_t` | `0x01` = Pause, `0x02` = Play, `0x06` = Stop, `0x0C` = Eject *(APK `packed-switch` accepts wire `0x00..0x0E` and remaps to internal UI codes; values `> 0x0E` are dropped)* |
| **`Data[9..10]`**| **Total Tracks** | `uint16_le`| Total tracks on active disc: `1`..`999` (`0x00FF` sentinel; `isLittleEndian=true`) |

---

### 3.3b Active Track CD-Text (`Cmd 0x98` — `CarCdText`)
* **Command ID:** `0x98` (`-0x68` in signed byte)
* **CAN Source:** `0x0A4` ISO-TP with header `payload[0] == 0x20` (Flow Control `0x09F`):
  * **Clear-on-Seek Single Frame (`LEN=5`):** `20 00 00 00 00` — sent automatically while seeking between tracks.
  * **Active Track Multi-Frame (`LEN=44`):** `20 00 58 <track_num>` + `20 B` null-padded Artist + `20 B` null-padded Title.
* **UART Payload (`LEN = 4..44`, within Hiworld `LEN <= 100` limit):**
  * `Data[0]`: `track_num` (`1..99`, `0` = unknown/clear)
  * `Data[1]`: `flags` (`bit 0 = 1` clear/seeking, `0` = valid text)
  * `Data[2]`: `artist_len` (`0..20`)
  * `Data[3..3+artist_len-1]`: trimmed ASCII/Latin-1 Artist bytes
  * `Data[3+artist_len]`: `title_len` (`0..20`)
  * `Data[4+artist_len..]`: trimmed ASCII/Latin-1 Title bytes
* **Resync:** Re-emitted alongside `Cmd 0x97` on `Cmd 0x0F`, `Cmd 0xAD [0x03, 0x02]` (CD active), source switch to CD, and 60 s periodic resync when cached.

### 3.3c 4-Track CD `LIST` Window (`Cmd 0x99` — `CarCdListRow`)
* **Command ID:** `0x99` (`-0x67` in signed byte)
* **CAN Source:** `0x125` ISO-TP with header `payload[0] == 0x70` (Flow Control `0x11F`, 166 bytes = 6-byte header `[0x70, total_tracks, start_track, flags, 0xFF, 0x00]` + `4 × 40 B` records of `20 B` Artist + `20 B` Title).
* **UART Payload (1 row per frame, 4 frames per `LIST` update, `LEN = 6..46`):**
  * `Data[0]`: `total_tracks` (`1..99`)
  * `Data[1]`: `start_track` (1-based track index of row 0)
  * `Data[2]`: `row_index` (`0..3`)
  * `Data[3]`: `flags` (`bit 0`: highlighted/active row, `bit 1`: last row in 4-row batch)
  * `Data[4]`: `artist_len` (`0..20`)
  * `Data[5..5+artist_len-1]`: Row Artist
  * `Data[5+artist_len]`: `title_len` (`0..20`)
  * `Data[6+artist_len..]`: Row Title

---

### 3.4 Radio Station Preset Memory List (`Cmd 0x85` — `CarRadioPreFrequency`)
* **Command ID:** `0x85` (`-0x7bt` in signed byte)  
* **Modes Supported:**
  1. **Standard Frequency Mode (Payload: 13 bytes, Wire: 18 bytes):**
     * `LEN`: `0x0D` (13 payload bytes)
     * `Data[0]`: Band code (`0x00` = FM1, `0x01` = FM2, `0x02` = FM3, `0x04` = FM-AST, `0x10` = AM, etc.)
     * `Data[1..2]`: Preset 1 Frequency (`uint16_be`, e.g. `875` $\to$ 87.5 MHz or `8750`)
     * `Data[3..4]`: Preset 2 Frequency (`uint16_be`)
     * `Data[5..6]`: Preset 3 Frequency (`uint16_be`)
     * `Data[7..8]`: Preset 4 Frequency (`uint16_be`)
     * `Data[9..10]`: Preset 5 Frequency (`uint16_be`)
     * `Data[11..12]`: Preset 6 Frequency (`uint16_be`)
  2. **Extended Station Names Mode (Payload: 49 bytes, Wire: 54 bytes):**
     * `LEN`: `0x31` (49 payload bytes)
     * **Data Source:** Decoded directly from native PSA CAN `0x125` ISO-TP station list broadcasts (triggered when `LIST` mode is open or stalk wheel scrolls).
     * **MDF Emulation / ISO-TP Flow Control:** When physical MDF is absent (`!psa_car_config_is_mdf_present()`), OpenCanbox automatically responds to First Frame (`pci == 0x10`) by delaying ~2 ms and sending Flow Control CTS `CAN ID 0x11F` (`DLC = 3`, `30 00 00`, STmin = 0 ms) for station list `0x125`, and `CAN ID 0x09F` (`DLC = 3`, `30 00 00`, STmin = 0 ms) for Radio Text `0x0A4`, so RD4 proceeds to stream Consecutive Frames (`0x21`..`0x29`) at maximum bus throughput without inter-frame delay. Payload byte 0 (`0x40`) is a list header and must never overwrite `radio->band`. Strip the 4-byte PSA header (e.g. `10 xx xx xx` when `payload[0] == 0x10`) and filter non-printable characters while preserving mid-string content until trailing null/spaces or carriage return. No periodic display emulation frames (such as `0x167`, `0x15B`, or `0x525`) are required for RD4 Radio Text.
     * `Data[0]`: Band code (`0x00` = FM1, etc.)
     * `Data[1..8]`: Preset 1 Station Name (8 ASCII bytes, e.g. `"JEDYNKA "`)
     * `Data[9..16]`: Preset 2 Station Name (8 ASCII bytes, e.g. `" RMF FM "`)
     * `Data[17..24]`: Preset 3 Station Name (8 ASCII bytes, e.g. `"RMF MAXX"`)
     * `Data[25..32]`: Preset 4 Station Name (8 ASCII bytes, e.g. `" TROJKA "`)
     * `Data[33..40]`: Preset 5 Station Name (8 ASCII bytes, e.g. `"102,9MHz"`)
     * `Data[41..48]`: Preset 6 Station Name (8 ASCII bytes, e.g. `"87.50   "`)
* **Headunit Route (`wc/PeugeotDataParser.smali::parseCarRadioPreFrequency`):**
  Populates `mPrefebArray[0..5]` in `PeugeotDataParser`. If payload length $\ge 0x31$ (49 bytes), parses 6×8B trimmed ASCII station names (`Data[1..48]`). If payload length is `7..48`, decodes 6 2-byte integers via `JavaDecodeUtil.byteArrToInt(..., isLittleEndian=false)` (`uint16_be`): for FM (`Data[0] < 0x10`), values $\ge 5000$ (`0x1388`) are divided by `100.0f` and values $< 5000$ by `10.0f`; for AM (`Data[0] >= 0x10`), formatted as raw integer kHz (`<= 0` renders empty).
* **Backward Compatibility:**
  If payload length $\le 6$, `PeugeotDataParser` routes the packet to `parseCentralState` (`SportModeInfo` for Peugeot 508 Eco/Sport Mode), ensuring full dual-purpose compatibility.

---

### 3.5 Audio Settings & Tone Adjustments (`Cmd 0x82` — `SoundEffectInfo`)
* **Command ID:** `0x82` (`-0x7et` in signed byte)  
* **Length (`LEN`):** `0x08` (8 payload bytes)  
* Maps master volume from CAN `0x1A5` and equalizer/fader/balance/tone from CAN `0x1E5`.

---

### 3.6 External Source & AUX Mode Radio UI Suppression (`0x84`, `0x85`, `0x86`)
* **Bug & Android APK Root Cause:**
  - In `dump_2026-10-12_19-07-34.log`, the vehicle audio source was set to AUX Input 1 (`0x165` Byte 2 = `0x40` $\to$ `source_mode = 0x20`).
  - OpenCanbox transmitted `Cmd 0x84` (`source_mode = 0x20`), but immediately followed it with `Cmd 0x85` (presets).
  - In `PeugeotDataParser.smali::parseCarRadioPreFrequency`, receiving `Cmd 0x85` takes `Data[0]` (e.g. `0x01` FM1) and directly overwrites `mCarRadioInfo.mBandType = Data[0]`, then invokes `notifyCarRadioState(mCarRadioInfo)`.
  - In `PeugeotDataController$3.smali::notifyCarRadioState`, when `mBandType < 0x20` while previously in an external source (`lastAudioSource >= 0x20`), the Android Head Unit assumes the user selected Radio and executes:
    `AppUtil.startCarApp(context, "com.qf.vehicle.activities.OriginalTuner");`
  - Furthermore, in `Cmd 0x84`, sending non-zero frequency, preset slots, or station names from background tuner CAN frames (`0x225`, `0x2A5`) while in AUX mode confused the Head Unit UI.
* **Firmware Implementation Rules:**
  1. **Strict Suppression of `Cmd 0x85` and `Cmd 0x86`:**
     - Whenever `radio->source_mode >= 0x20` (AUX 1 `0x20`, AUX 2 `0x21`, CD `0x30`, CDC `0x31`, Standby `0xFF`) or `radio->power_status == 0`, `hiworld_send_radio_presets()` and `hiworld_send_radio_text()` return immediately with zero transmission.
  2. **Field Blanking in `Cmd 0x84`:**
     - When `radio->source_mode >= 0x20`, `Frequency LSB`, `Frequency MSB`, `Preset Slot`, and `Indicators` are strictly set to `0x00`. The 8-byte station name is padded with 8 spaces (`"        "`).
  3. **Router Decoupling:**
     - Background CAN frames (`0x225`, `0x2A5`, `0x0A4`) broadcast continuously by the RD4 unit while in AUX mode must NOT trigger UART telemetry transmissions unless `source_mode` or `power_status` changes.
  4. **State Transition Refresh:**
     - Upon switching back from an external source to radio tuner (`old_src >= 0x20 && new_src < 0x20`), `Cmd 0x85` (presets) and `Cmd 0x86` (radiotext) are refreshed.
  5. **Periodic 60s Resync:**
     - The periodic 60-second bulk resync emits `Cmd 0x84`, but skips `Cmd 0x85` and `Cmd 0x86` when `source_mode >= 0x20`.

---

## 4. Headunit Query & Handshake Resync Handling

* **Tuner Resume Query (`forwardType(0x0F)`):** Head Unit requests immediate radio state. The CAN Box immediately retransmits cached **`Cmd 0x84`** and **`Cmd 0x86`**, and triggers a closed-loop station list refresh scroll sequence:
  1. **Forward Step (+1):** Injects a forward rotary step on `0x21F` (Station 1 $\rightarrow$ 2) and starts a 500 ms timeout timer.
  2. **RD4 Movement Verification:** Waits for RD4 confirmation on CAN `0x225` (`preset_slot` or `freq_0_1mhz` changed).
  3. **Return Step (-1):** Upon confirming transition to Station 2, settles for 60 ms and injects a return rotary step on `0x21F` (Station 2 $\rightarrow$ 1).
  4. **Timeout & Safe Abort Guard:** If RD4 does not move within 500 ms, the forward step (+1) is repeated once. If the second attempt also times out, the sequence is aborted immediately without sending the return step (-1), preventing a circular wrap from Station 1 backwards to Station 6.
* **Media Resume Queries (`forwardType(0x11)` / `forwardType(0x12)`):** Head Unit requests CD changer playback state. The CAN Box must immediately retransmit cached **`Cmd 0x97`**.
* **Periodic Resync:** To protect against unannounced Head Unit reboots, the CAN Box retransmits all cached state frames at a slow 60-second periodic interval.

---

## 5. Pure C99 Implementation Blueprint

The following standalone module implements the decoders, static ISO-TP reassembly, state management, and Hiworld serialization with zero heap allocation:

```c
#ifndef CANBOX_HIWORLD_PEUGEOT_407_RD4_H
#define CANBOX_HIWORLD_PEUGEOT_407_RD4_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define HIWORLD_SOF1                0x5A
#define HIWORLD_SOF2                0xA5

#define HIWORLD_CMD_RADIO_STATE     0x84
#define HIWORLD_CMD_RADIO_TEXT      0x86
#define HIWORLD_CMD_MEDIA_STATE     0x97
#define HIWORLD_CMD_SOUND_EFFECT    0x82

#define PSA_CAN_ID_ETAT_AUTORADIO   0x165
#define PSA_CAN_ID_VOLUME_RADIO     0x1A5
#define PSA_CAN_ID_REGLAGES_SON     0x1E5
#define PSA_CAN_ID_ETAT_TUNER       0x225
#define PSA_CAN_ID_NOM_STATION      0x2A5
#define PSA_CAN_ID_TEXTE_RADIO      0x0A4
#define PSA_CAN_ID_CD_CHANGER       0x3A6

/* Maximum RadioText buffer size */
#define PSA_RD4_MAX_RADIO_TEXT_LEN  64

/* State structures */
typedef struct {
    uint8_t  source_mode;       /* Hiworld source code */
    uint8_t  band;              /* 0x00=FM1, 0x01=FM2, 0x04=FMAST, 0x10=AM */
    uint16_t freq_0_1mhz;       /* Frequency in 0.1 MHz units (FM) or kHz (AM) */
    uint8_t  preset_slot;       /* 0=manual, 1..6 */
    uint8_t  indicators;        /* TA, ST, RDS, SCAN, REG, RDTEXT, AUTO.P */
    uint8_t  power_status;      /* 0=off, 1=playing, 2=seeking, 3=mute */
    char     station_name[9];   /* 8 ASCII chars + null terminator */
    char     radio_text[PSA_RD4_MAX_RADIO_TEXT_LEN + 1];
    uint8_t  radio_text_len;
} psa_rd4_radio_state_t;

typedef struct {
    uint8_t  active_disc;       /* 1..6 */
    uint8_t  discs_loaded_mask; /* Bit 0..5 */
    uint8_t  disc_format;       /* 0=CDDA, 1=MP3 */
    uint16_t track_num;         /* 1..999 */
    uint16_t total_tracks;      /* 1..999 */
    uint8_t  elapsed_min;       /* 0..59 */
    uint8_t  elapsed_sec;       /* 0..59 */
    uint8_t  play_modes;        /* Bit 0: RND, Bit 1: SCAN, Bit 2: RPT */
    uint8_t  play_status;       /* 0=stop, 1=play, 2=pause */
} psa_rd4_cdc_state_t;

/* Static ISO-TP Multi-frame Reassembler */
typedef struct {
    uint8_t  buffer[PSA_RD4_MAX_RADIO_TEXT_LEN + 8];
    uint16_t total_length;
    uint16_t received_length;
    uint8_t  next_sn;
    bool     active;
} psa_isotp_rx_ctx_t;

typedef void (*canbox_uart_tx_fn)(const uint8_t *buf, size_t len);

typedef struct {
    psa_rd4_radio_state_t radio;
    psa_rd4_cdc_state_t   cdc;
    psa_isotp_rx_ctx_t    isotp;
    canbox_uart_tx_fn     uart_tx;
} psa_rd4_media_ctx_t;

/* Initialize context */
static inline void psa_rd4_media_init(psa_rd4_media_ctx_t *ctx, canbox_uart_tx_fn tx_fn) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->uart_tx = tx_fn;
    ctx->radio.source_mode = 0xFF; /* Standby / Off */
    memset(ctx->radio.station_name, ' ', 8);
    ctx->radio.station_name[8] = '\0';
}

/* Transmit Hiworld Radio State (Cmd 0x84) */
static inline void psa_rd4_send_hiworld_0x84(psa_rd4_media_ctx_t *ctx) {
    if (!ctx || !ctx->uart_tx) return;

    uint8_t frame[32];
    uint8_t len = 14; /* Standard 14 payload bytes */

    frame[0] = HIWORLD_SOF1;
    frame[1] = HIWORLD_SOF2;
    frame[2] = len;
    frame[3] = HIWORLD_CMD_RADIO_STATE;

    /* If in external source, send source code; otherwise send radio band */
    if (ctx->radio.source_mode >= 0x20) {
        frame[4] = ctx->radio.source_mode;
    } else {
        frame[4] = ctx->radio.band;
    }

    /* Frequency uint16_be */
    if (ctx->radio.source_mode < 0x20 && ctx->radio.power_status != 0) {
        frame[5] = (uint8_t)((ctx->radio.freq_0_1mhz >> 8) & 0xFF);
        frame[6] = (uint8_t)(ctx->radio.freq_0_1mhz & 0xFF);
    } else {
        frame[5] = 0x00;
        frame[6] = 0x00;
    }

    frame[7]  = ctx->radio.preset_slot;
    frame[8]  = ctx->radio.indicators;
    frame[9]  = ctx->radio.power_status;

    /* 8-Byte ASCII Station Name */
    for (size_t i = 0; i < 8; i++) {
        frame[10 + i] = (uint8_t)ctx->radio.station_name[i];
    }

    /* Checksum: ((LEN + CMD + sum(DATA)) - 1) & 0xFF */
    uint8_t sum = len + HIWORLD_CMD_RADIO_STATE;
    for (size_t i = 4; i < 4 + len; i++) {
        sum += frame[i];
    }
    frame[4 + len] = (uint8_t)((sum - 1) & 0xFF);

    ctx->uart_tx(frame, 5 + len);
}

/* Transmit Hiworld Standalone RadioText (Cmd 0x86) */
static inline void psa_rd4_send_hiworld_0x86(psa_rd4_media_ctx_t *ctx) {
    if (!ctx || !ctx->uart_tx || ctx->radio.radio_text_len == 0) return;

    uint8_t frame[72];
    uint8_t len = ctx->radio.radio_text_len;
    if (len > PSA_RD4_MAX_RADIO_TEXT_LEN) len = PSA_RD4_MAX_RADIO_TEXT_LEN;

    frame[0] = HIWORLD_SOF1;
    frame[1] = HIWORLD_SOF2;
    frame[2] = len;
    frame[3] = HIWORLD_CMD_RADIO_TEXT;

    memcpy(&frame[4], ctx->radio.radio_text, len);

    uint8_t sum = len + HIWORLD_CMD_RADIO_TEXT;
    for (size_t i = 0; i < len; i++) {
        sum += (uint8_t)ctx->radio.radio_text[i];
    }
    frame[4 + len] = (uint8_t)((sum - 1) & 0xFF);

    ctx->uart_tx(frame, 5 + len);
}

/* Transmit Hiworld CD Changer State (Cmd 0x97) */
static inline void psa_rd4_send_hiworld_0x97(psa_rd4_media_ctx_t *ctx) {
    if (!ctx || !ctx->uart_tx) return;

    uint8_t frame[16];
    uint8_t len = 0x0B; /* 11 payload bytes */

    frame[0] = HIWORLD_SOF1;
    frame[1] = HIWORLD_SOF2;
    frame[2] = len;
    frame[3] = HIWORLD_CMD_MEDIA_STATE;

    frame[4]  = ctx->cdc.active_disc;
    frame[5]  = ctx->cdc.discs_loaded_mask;
    frame[6]  = ctx->cdc.disc_format;
    frame[7]  = (uint8_t)((ctx->cdc.track_num >> 8) & 0xFF);
    frame[8]  = (uint8_t)(ctx->cdc.track_num & 0xFF);
    frame[9]  = ctx->cdc.elapsed_min;
    frame[10] = ctx->cdc.elapsed_sec;
    frame[11] = ctx->cdc.play_modes;
    frame[12] = ctx->cdc.play_status;
    frame[13] = (uint8_t)((ctx->cdc.total_tracks >> 8) & 0xFF);
    frame[14] = (uint8_t)(ctx->cdc.total_tracks & 0xFF);

    uint8_t sum = len + HIWORLD_CMD_MEDIA_STATE;
    for (size_t i = 4; i <= 14; i++) {
        sum += frame[i];
    }
    frame[15] = (uint8_t)((sum - 1) & 0xFF);

    ctx->uart_tx(frame, 16);
}

/* Decode CAN 0x165 (ETAT_AUTORADIO) */
static inline void psa_rd4_process_can_0x165(psa_rd4_media_ctx_t *ctx, const uint8_t *d, uint8_t dlc) {
    if (!ctx || !d || dlc < 3) return;

    uint8_t src = (d[2] >> 4) & 0x0F;
    switch (src) {
        case 0x1: /* Tuner */
            ctx->radio.source_mode = ctx->radio.band;
            ctx->radio.power_status = 0x01;
            break;
        case 0x2: /* Internal CD */
            ctx->radio.source_mode = 0x30;
            ctx->radio.power_status = 0x01;
            break;
        case 0x3: /* CDC */
            ctx->radio.source_mode = 0x31;
            ctx->radio.power_status = 0x01;
            break;
        case 0x4: /* AUX 1 */
            ctx->radio.source_mode = 0x20;
            ctx->radio.power_status = 0x01;
            break;
        case 0x5: /* AUX 2 */
            ctx->radio.source_mode = 0x21;
            ctx->radio.power_status = 0x01;
            break;
        default:
            ctx->radio.source_mode = 0xFF;
            ctx->radio.power_status = 0x00;
            break;
    }
    psa_rd4_send_hiworld_0x84(ctx);
}

/* Decode CAN 0x225 (ETAT_TUNER) */
static inline void psa_rd4_process_can_0x225(psa_rd4_media_ctx_t *ctx, const uint8_t *d, uint8_t dlc) {
    if (!ctx || !d || dlc < 5) return;

    /* Indicator flags: preserve TA bit (0x80) if 0x265 is authoritative on bus */
    uint8_t indicators = s_have_0x265 ? (ctx->radio.indicators & 0x80) : 0;
    if (!s_have_0x265 && (d[0] & 0x04)) indicators |= 0x80; /* TA fallback */
    if (d[0] & 0x20) indicators |= 0x20; /* RDS */
    if (d[0] & 0x40) indicators |= 0x10; /* SCAN */
    if (ctx->radio.radio_text_len > 0) indicators |= 0x04; /* RDTEXT */
    ctx->radio.indicators = indicators;

    /* Seeking / Tuning status (do not overwrite source transition mute 0x03) */
    if (ctx->radio.power_status == 0x01 || ctx->radio.power_status == 0x02) {
        ctx->radio.power_status = (d[0] & 0x08) ? 0x02 : 0x01;
    }

    /* Preset memory: 0=manual, 1..6 (encoded as 0x10..0x60 or 0x01..0x06) */
    ctx->radio.preset_slot = (d[1] >= 0x10) ? ((d[1] >> 4) & 0x0F) : (d[1] & 0x0F);

    /* Band conversion */
    uint8_t raw_band = d[2];
    if (raw_band == 0x10 || raw_band == 0x90)      ctx->radio.band = 0x00; /* FM1 */
    else if (raw_band == 0x20 || raw_band == 0xA0) ctx->radio.band = 0x01; /* FM2 */
    else if (raw_band == 0x40 || raw_band == 0xC0) ctx->radio.band = 0x04; /* FM-AST */
    else if (raw_band == 0x50 || raw_band == 0xD0) ctx->radio.band = 0x10; /* AM */

    /* Frequency conversion: Raw to 0.1 MHz (clear RDS text only on frequency change) */
    uint16_t raw_freq = ((uint16_t)d[3] << 8) | d[4];
    uint16_t new_freq = (ctx->radio.band < 0x10) ? ((raw_freq / 2) + 500) : raw_freq;
    if (ctx->radio.freq_0_1mhz != new_freq) {
        ctx->radio.freq_0_1mhz = new_freq;
        memset(ctx->radio.station_name, 0, sizeof(ctx->radio.station_name));
        memset(ctx->radio.radio_text, 0, sizeof(ctx->radio.radio_text));
        ctx->radio.radio_text_len = 0;
        ctx->radio.indicators &= (uint8_t)~0x04;
    }

    if (ctx->radio.source_mode < 0x20) {
        ctx->radio.source_mode = ctx->radio.band;
    }

    psa_rd4_send_hiworld_0x84(ctx);
}

/* Decode CAN 0x265 (INFO_TUNER — authoritative for TA indicator 0x80 and ST 0x40) */
static inline void psa_rd4_process_can_0x265(psa_rd4_media_ctx_t *ctx, const uint8_t *d, uint8_t dlc) {
    if (!ctx || !d || dlc < 1) return;
    s_have_0x265 = true;

    /* Byte 0 Bit 4 (0x10): TA (Traffic Announcement priority) -> Hiworld Indicator bit 7 (0x80) */
    if (d[0] & 0x10) {
        ctx->radio.indicators |= 0x80;
    } else {
        ctx->radio.indicators &= ~0x80;
    }

    /* Byte 0 Bit 5 (0x20): Stereo Reception (ST) -> Hiworld Indicator bit 6 (0x40) */
    if (d[0] & 0x20) {
        ctx->radio.indicators |= 0x40;
    } else {
        ctx->radio.indicators &= ~0x40;
    }
}

/* Decode CAN 0x2A5 (NOM_STATION) */
static inline void psa_rd4_process_can_0x2A5(psa_rd4_media_ctx_t *ctx, const uint8_t *d, uint8_t dlc) {
    if (!ctx || !d || dlc < 8) return;

    memcpy(ctx->radio.station_name, d, 8);
    ctx->radio.station_name[8] = '\0';

    psa_rd4_send_hiworld_0x84(ctx);
}

/* Decode CAN 0x0A4 (TEXTE_RADIO) with Static ISO-TP Reassembly */
static inline void psa_rd4_process_can_0x0a4(psa_rd4_media_ctx_t *ctx, const uint8_t *d, uint8_t dlc) {
    if (!ctx || !d || dlc < 2) return;

    uint8_t pci = d[0] & 0xF0;

    /* Single Frame (0x0N) */
    if (pci == 0x00) {
        uint8_t len = d[0] & 0x0F;
        if (len > 0 && len <= (dlc - 1)) {
            const uint8_t *payload = &d[1];
            /* Strip 4-byte prefix 10 00 00 00 if present */
            if (len > 4 && payload[0] == 0x10 && payload[1] == 0x00 && payload[2] == 0x00 && payload[3] == 0x00) {
                payload += 4;
                len -= 4;
            }
            if (len > PSA_RD4_MAX_RADIO_TEXT_LEN) len = PSA_RD4_MAX_RADIO_TEXT_LEN;
            memcpy(ctx->radio.radio_text, payload, len);
            ctx->radio.radio_text[len] = '\0';
            ctx->radio.radio_text_len = len;
            psa_rd4_send_hiworld_0x86(ctx);
        }
        ctx->isotp.active = false;
        return;
    }

    /* First Frame (0x1N) */
    if (pci == 0x10) {
        uint16_t total_len = (((uint16_t)(d[0] & 0x0F)) << 8) | d[1];
        if (total_len > sizeof(ctx->isotp.buffer)) total_len = sizeof(ctx->isotp.buffer);

        uint8_t chunk_len = dlc - 2;
        memcpy(ctx->isotp.buffer, &d[2], chunk_len);
        ctx->isotp.total_length    = total_len;
        ctx->isotp.received_length = chunk_len;
        ctx->isotp.next_sn         = 1;
        ctx->isotp.active          = true;
        return;
    }

    /* Consecutive Frame (0x2N) */
    if (pci == 0x20 && ctx->isotp.active) {
        uint8_t sn = d[0] & 0x0F;
        if (sn == (ctx->isotp.next_sn & 0x0F)) {
            uint8_t chunk_len = dlc - 1;
            if (ctx->isotp.received_length + chunk_len > ctx->isotp.total_length) {
                chunk_len = (uint8_t)(ctx->isotp.total_length - ctx->isotp.received_length);
            }
            memcpy(&ctx->isotp.buffer[ctx->isotp.received_length], &d[1], chunk_len);
            ctx->isotp.received_length += chunk_len;
            ctx->isotp.next_sn = (ctx->isotp.next_sn + 1) & 0x0F;

            /* Completed reassembly */
            if (ctx->isotp.received_length >= ctx->isotp.total_length) {
                const uint8_t *payload = ctx->isotp.buffer;
                uint16_t len = ctx->isotp.total_length;

                /* Strip 4-byte prefix 10 00 00 00 if present */
                if (len > 4 && payload[0] == 0x10 && payload[1] == 0x00 && payload[2] == 0x00 && payload[3] == 0x00) {
                    payload += 4;
                    len -= 4;
                }
                if (len > PSA_RD4_MAX_RADIO_TEXT_LEN) len = PSA_RD4_MAX_RADIO_TEXT_LEN;

                memcpy(ctx->radio.radio_text, payload, len);
                ctx->radio.radio_text[len] = '\0';
                ctx->radio.radio_text_len = (uint8_t)len;

                psa_rd4_send_hiworld_0x86(ctx);
                ctx->isotp.active = false;
            }
        } else {
            /* Sequence error */
            ctx->isotp.active = false;
        }
    }
}

/* Decode CAN 0x3A6 (CDC_STATUS) */
static inline void psa_rd4_process_can_0x3a6(psa_rd4_media_ctx_t *ctx, const uint8_t *d, uint8_t dlc) {
    if (!ctx || !d || dlc < 7) return;

    ctx->cdc.active_disc       = d[1];
    ctx->cdc.track_num         = d[2];
    ctx->cdc.total_tracks      = d[3];
    ctx->cdc.elapsed_min       = d[4];
    ctx->cdc.elapsed_sec       = d[5];
    ctx->cdc.play_modes        = d[6];

    /* Disc slot bitmask */
    if (ctx->cdc.active_disc >= 1 && ctx->cdc.active_disc <= 6) {
        ctx->cdc.discs_loaded_mask |= (1 << (ctx->cdc.active_disc - 1));
        ctx->cdc.play_status = 0x01; /* Play */
    } else {
        ctx->cdc.play_status = 0x00; /* Stop */
    }

    psa_rd4_send_hiworld_0x97(ctx);
}

#endif /* CANBOX_HIWORLD_PEUGEOT_407_RD4_H */
```

---

## 6. Verification Test Vectors & Reference Scenarios

### Vector 1: FM Tuner Playback at 102.50 MHz (Preset 1, RDS Active, Station "RMF FM")
* **CAN Injections:**
  1. `0x165` (Source = Tuner):
     ```bash
     cansend vcan0 165#CC541002
     ```
  2. `0x225` (FM1, Preset 1, RDS Lock, 102.50 MHz $\to$ raw $1050 \to \mathtt{0x041A}$):
     ```bash
     cansend vcan0 225#200190041A
     ```
  3. `0x2A5` (Station Name `"RMF FM  "`):
     ```bash
     cansend vcan0 2A5#524D4620464D2020
     ```
* **Expected Hiworld Output (`Cmd 0x84`):**
  - **Frame:** `5A A5 0E 84 00 04 01 01 20 01 52 4D 46 20 46 4D 20 20 6B`
  - *Breakdown:*
    - Header: `5A A5`
    - Length: `0E` (14 bytes)
    - Cmd ID: `84` (`CarRadioState`)
    - Payload: `00` (FM1), `04 01` ($1025 = 102.50\text{ MHz}$), `01` (Preset 1), `20` (RDS active), `01` (Playing), `"RMF FM  "`
    - Checksum: `0x6B`

---

### Vector 2: Dynamic RDS RadioText Stream ("Queen - Bohemian Rhapsody")
* **Text Length:** 25 bytes.
* **Prepended with 4-byte prefix:** `10 00 00 00 51 75 65 65 6E 20 2D 20 42 6F 68 65 6D 69 61 6E 20 52 68 61 70 73 6F 64 79` (Total 29 bytes).
* **ISO-TP CAN Injections (`0x0A4`):**
  - First Frame (Length 29 = `0x01D`):
    ```bash
    cansend vcan0 0A4#101D100000005175
    ```
  - Consecutive Frame 1:
    ```bash
    cansend vcan0 0A4#2165656E202D2042
    ```
  - Consecutive Frame 2:
    ```bash
    cansend vcan0 0A4#226F68656D69616E
    ```
  - Consecutive Frame 3:
    ```bash
    cansend vcan0 0A4#232052686170736F
    ```
  - Consecutive Frame 4:
    ```bash
    cansend vcan0 0A4#2464790000000000
    ```
* **Expected Hiworld Standalone Output (`Cmd 0x86`):**
  - **Wire Frame:** `5A A5 19 86 51 75 65 65 6E 20 2D 20 42 6F 68 65 6D 69 61 6E 20 52 68 61 70 73 6F 64 79 [CSUM]`
  - Pushes text directly into `mRadioText` and initiates marquee animation on `tv_radio_text`.

---

### Vector 3: CD Changer Playback (Disc 2, Track 14, Total 20, Time 03:45, Random)
* **CAN Injection (`0x3A6`):**
  ```bash
  cansend vcan0 3A6#00020E14032D0100
  ```
  *(Byte 1=Disc 2, Byte 2=Track 14, Byte 3=Total 20, Byte 4=Min 3, Byte 5=Sec 45, Byte 6=Flags 0x01)*
* **Expected Hiworld Output (`Cmd 0x97`):**
  - **Frame:** `5A A5 0B 97 02 02 00 00 0E 03 2D 01 01 00 14 00`
  - *Breakdown:*
    - Header: `5A A5`
    - Length: `0B` (11 bytes)
    - Cmd ID: `97`
    - Payload: `02` (Disc 2), `02` (Slot 2 loaded), `00` (CDDA), `00 0E` (Track 14), `03` (3 min), `2D` (45 sec), `01` (Random), `01` (Playing), `00 14` (20 total tracks)
    - Checksum: `((0x0B + 0x97 + sum(Payload)) - 1) & 0xFF = 0x00`

---

## 7. Aspects Identified for Manual Verification

The following edge cases and protocol interactions require bench testing with physical hardware:

1. **CAN `0x0A4` Control Prefix Invariance:**
   - Real Peugeot 407 captures show the `10 00 00 00` prefix preceding RadioText on Blaupunkt RD4 N1/N2 units.
   - *Manual Check:* Verify whether Continental and Bosch RD4 MP3 variants emit the identical 4-byte prefix or send pure raw ASCII directly following the ISO-TP length header.
2. **AM Waveband Frequency Representation on CAN `0x225`:**
   - In FM mode, $f_{\text{MHz}} = \text{raw} \times 0.05 + 50.0$.
   - *Manual Check:* Verify if Medium Wave (AM) raw values on CAN `0x225` directly represent frequency in kHz, or if a different linear scaling formula applies.
3. **Stereo Reception Indicator Bit:**
   - Bit 6 of Hiworld `Cmd 0x84 Data[4]` is the `ST` (Stereo) indicator.
   - *Manual Check:* Determine whether PSA `0x225` or `0x265` carries a distinct Stereo flag, or whether Hiworld Head Units expect bit 6 to mirror the `RDS` locked flag (`0x20`).
4. **CDC Multi-Disc Loaded Bitmask Synthesis:**
   - PSA CAN `0x3A6` only explicitly reports the active disc index.
   - *Manual Check:* Verify whether external CD changers broadcast the full multi-disc magazine presence mask on auxiliary CDC bus frames (`0x131` / `0x1A0`), or whether synthesizing `1 << (active_disc - 1)` is sufficient for the Android media player.
5. **Head Unit Auto-Switch Debounce Window:**
   - When switching radio presets rapidly, `0x225` frequency frames may arrive before `0x2A5` station name frames.
   - *Manual Check:* Verify whether debouncing `Cmd 0x84` transmission by 50–100 ms prevents empty/stale station name rendering on the Android screen during fast manual seeking.

---

# Peugeot RD4 CD Player & CD Changer (CDC) Firmware Uplink Specification

## Document Target: CAN Box Firmware Developer & Firmware AI Agents
**Applicable Vehicle Platforms:** PSA Peugeot 407, 307, 207, 308, 607, 807, Citroën C4, C5 (RD4 Audio Architecture)  
**Target Head Unit Application:** `com.qf.vehicle.activities.OriginalMediaPlayer` ("Car CD" UI)  
**Target Hardware Protocol:** Hiworld PSA CAN Box UART Protocol (38400 baud, 8N1)  
**Reference Codebase:** `QF_Canbus_system` (`PeugeotDataParser.smali`, `OriginalMediaPlayer.smali`, `CarMediaState.smali`)

---

## 1. Architectural Overview

In PSA vehicles equipped with the RD4 audio system, CD audio playback is handled either by the **single internal in-dash CD drive** inside the RD4 head unit, or by an **optional external 6-disc CD Changer (CDC)** (typically manufactured by Blaupunkt/Clarion and mounted in the glovebox or boot).

The CAN Box MCU sits between the vehicle's low-speed body CAN network (**CAN-CONFORT at 125 kbps**) and the Android Head Unit (connected via **UART serial at 38400 baud**).

```
 +-------------------------------------------------------+
 |                 PSA Vehicle Bus (125 kbps)            |
 |                                                       |
 |   [RD4 In-Dash CD / External 6-Disc CDC]              |
 |          |                                            |
 |          | CAN 0x165 (RD4 Audio Source: 0x2 = CD)     |
 |          | CAN 0x365 (CD Disc Info: Total Tracks)     |
 |          | CAN 0x3A5 (CD Track & Playback Elapsed)    |
 |          | CAN 0x325 (CD Drive / Tray Mechanism)      |
 |          | CAN 0x3A6 (Optional 6-Disc CDC Telemetry)  |
 |          | CAN 0x0A4 (CD-Text & MP3 ID3 Tags)         |
 +----------|--------------------------------------------+
            v
 +-------------------------------------------------------+
 |             CAN Box MCU (Firmware Agent)              |
 |  - Reads CAN-CONFORT frames                           |
 |  - Tracks CD playback state machine                   |
 |  - Packages data into Hiworld UART frames             |
 +-------------------------------------------------------+
            |
            | UART Serial (38400 baud, 8N1)
            | Cmd 0x97 (CarCdPlayInfo: Disc, Track, Time, Status)
            | Cmd 0x84 (Audio Source: 0x30 = CD, 0x31 = CDC)
            v
 +-------------------------------------------------------+
 |         Android Head Unit (com.qf.vehicle)            |
 |                                                       |
 |   PeugeotDataParser -> CarMediaState                  |
 |          |                                            |
 |          v                                            |
 |   OriginalMediaPlayer (media_player.xml)              |
 |   - Active Disc & Track (e.g. "5/18")                 |
 |   - Elapsed Duration (e.g. "02:35")                   |
 |   - Status: "Play", "Pause", "Loading", "Eject"       |
 |   - 6 Disc Magazine Slot Statuses (In/Out/Play)       |
 +-------------------------------------------------------+

+------------+------------+------------+------------+-----------------------+------------+
| SYNC 1     | SYNC 2     | LENGTH     | CMD        | DATA PAYLOAD (11 B)   | CHECKSUM   |
| 0x5A       | 0xA5       | 0x0B       | 0x97       | Data[0] .. Data[10]   | CS         |
+------------+------------+------------+------------+-----------------------+------------+
smali
invoke-static {p1, v1, 2, true}, Lcom/qf/vehicle/utils/JavaDecodeUtil;->byteArrToInt([BIIZ)I

                       +------------------------------+
                       | User Presses SOURCE -> CD    |
                       +------------------------------+
                                      |
                 +--------------------+--------------------+
                 |                                         |
                 v                                         v
   +---------------------------+             +---------------------------+
   |   Hiworld Frame Cmd 0x84  |             |   Hiworld Frame Cmd 0x97  |
   |   Audio Source Frame      |             |   Media Playback Frame    |
   +---------------------------+             +---------------------------+
   | Data[0] = 0x30 (CD)       |             | Data[0]  = 0x01 (Disc 1)  |
   | Data[1..2] = 0x0000       |             | Data[1]  = 0x01 (Present) |
   | Data[3] = 0x00            |             | Data[3..4] = 0x05, 0x00   |
   | Data[5] = 0x01 (Power On) |             | Data[5..6] = 0x02, 0x23   |
   | Data[6..13] = "CD      "  |             | Data[8]  = 0x02 (Play)    |
   +---------------------------+             +---------------------------+
c
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define HIWORLD_SYNC_1          0x5A
#define HIWORLD_SYNC_2          0xA5
#define HIWORLD_CMD_CD_PLAY     0x97
#define HIWORLD_CMD_AUDIO_SRC   0x84

/* Playback Status Codes for Cmd 0x97 Data[8] */
typedef enum {
    HIWORLD_CD_STATUS_READ    = 0x00,
    HIWORLD_CD_STATUS_PAUSE   = 0x01,
    HIWORLD_CD_STATUS_PLAY    = 0x02,
    HIWORLD_CD_STATUS_FF      = 0x03,
    HIWORLD_CD_STATUS_STOP    = 0x06,
    HIWORLD_CD_STATUS_EJECT   = 0x0C,
    HIWORLD_CD_STATUS_LOADING = 0x0D,
    HIWORLD_CD_STATUS_ERROR   = 0x0E
} hiworld_cd_status_t;

/* Playback Mode Flags for Cmd 0x97 Data[7] */
#define HIWORLD_CD_MODE_SCAN_TRACK    (1 << 7)
#define HIWORLD_CD_MODE_SCAN_DISC     (1 << 6)
#define HIWORLD_CD_MODE_REPEAT_TRACK  (1 << 5)
#define HIWORLD_CD_MODE_REPEAT_DISC   (1 << 4)
#define HIWORLD_CD_MODE_RANDOM_TRACK  (1 << 3)
#define HIWORLD_CD_MODE_RANDOM_DISC   (1 << 2)

/**
 * Calculates the standard Hiworld checksum.
 * Formula: ((Length + Cmd + sum(Data)) - 1) & 0xFF
 */
static uint8_t hiworld_calc_checksum(uint8_t len, uint8_t cmd, const uint8_t *payload) {
    uint16_t sum = len + cmd;
    for (uint8_t i = 0; i < len; i++) {
        sum += payload[i];
    }
    return (uint8_t)((sum - 1) & 0xFF);
}

/**
 * Builds a 16-byte Hiworld CD Media Status packet (Cmd 0x97).
 *
 * @param out_buf       Output buffer (must be at least 16 bytes).
 * @param disc_slot     Active disc slot (1..6).
 * @param loaded_mask   Loaded disc slots bitmask (bit 0 = disc 1, etc.).
 * @param mp3_mask      MP3 format bitmask (bit 0 = disc 1 is MP3).
 * @param track_num     Current track (1..999, Little-Endian).
 * @param minutes       Elapsed minutes (0..59).
 * @param seconds       Elapsed seconds (0..59).
 * @param mode_flags    Playback modes (repeat, random, scan).
 * @param status        Playback status enum (0x02 = Play, 0x01 = Pause, etc.).
 * @param total_tracks  Total tracks on current disc (1..999, Little-Endian).
 * @return              Total bytes written (16).
 */
int build_hiworld_cd_packet(
    uint8_t *out_buf,
    uint8_t disc_slot,
    uint8_t loaded_mask,
    uint8_t mp3_mask,
    uint16_t track_num,
    uint8_t minutes,
    uint8_t seconds,
    uint8_t mode_flags,
    hiworld_cd_status_t status,
    uint16_t total_tracks
) {
    uint8_t payload[11];

    payload[0]  = disc_slot & 0x0F;
    payload[1]  = loaded_mask & 0x3F;
    payload[2]  = mp3_mask & 0x3F;
    payload[3]  = (uint8_t)(track_num & 0xFF);        /* Little-endian Lo */
    payload[4]  = (uint8_t)((track_num >> 8) & 0xFF); /* Little-endian Hi */
    payload[5]  = minutes;
    payload[6]  = seconds;
    payload[7]  = mode_flags;
    payload[8]  = (uint8_t)status;
    payload[9]  = (uint8_t)(total_tracks & 0xFF);        /* Little-endian Lo */
    payload[10] = (uint8_t)((total_tracks >> 8) & 0xFF); /* Little-endian Hi */

    out_buf[0] = HIWORLD_SYNC_1;
    out_buf[1] = HIWORLD_SYNC_2;
    out_buf[2] = 0x0B;  /* Payload length */
    out_buf[3] = HIWORLD_CMD_CD_PLAY;
    memcpy(&out_buf[4], payload, 11);
    out_buf[15] = hiworld_calc_checksum(0x0B, HIWORLD_CMD_CD_PLAY, payload);

    return 16;
}
```

---

## 7. Concrete Wire Frame Examples & Hex Dumps

### Example 1: Single In-Dash CD, Playing Track 5 of 18 at 02:35 (Normal Playback)
* Disc Slot: `1` (`0x01`)
* Discs Loaded: Disc 1 Present (`0x01`)
* Format: Audio CD (`0x00`)
* Track: `5` &rarr; `0x05 0x00` (`uint16_le`)
* Elapsed: `2 min 35 sec` &rarr; `0x02 0x23`
* Mode: Normal (`0x00`)
* Status: Playing (`0x02`)
* Total Tracks: `18` &rarr; `0x12 0x00` (`uint16_le`)

**Raw Hex Wire Frame (16 bytes):**
```
5A A5 0B 97 01 01 00 05 00 02 23 00 02 12 00 E1
```
*Checksum check:* `(0x0B + 0x97 + 0x01 + 0x01 + 0x00 + 0x05 + 0x00 + 0x02 + 0x23 + 0x00 + 0x02 + 0x12 + 0x00) - 1 = 0x0E2 - 1 = 0xE1`.

---

### Example 2: 6-Disc CDC, All Slots Full, Disc 3 Playing Track 12 of 24 at 00:45, Repeat Track Active
* Disc Slot: `3` (`0x03`)
* Discs Loaded: Slots 1..6 Full (`0x3F`)
* Format: Audio CD (`0x00`)
* Track: `12` (`0x000C`) &rarr; `0x0C 0x00` (`uint16_le`)
* Elapsed: `0 min 45 sec` &rarr; `0x00 0x2D`
* Mode: Repeat Track (`0x20` / Bit 5)
* Status: Playing (`0x02`)
* Total Tracks: `24` (`0x0018`) &rarr; `0x18 0x00` (`uint16_le`)

**Raw Hex Wire Frame (16 bytes):**
```
5A A5 0B 97 03 3F 00 0C 00 00 2D 20 02 18 00 52
```

---

### Example 3: Single In-Dash CD Paused at 01:10 on Track 2
* Status: Paused (`0x01`)
* Track: `2` &rarr; `0x02 0x00`
* Elapsed: `1 min 10 sec` &rarr; `0x01 0x0A`

**Raw Hex Wire Frame (16 bytes):**
```
5A A5 0B 97 01 01 00 02 00 01 0A 00 01 12 00 C2
```

---

### Example 4: CD Changer Magazine Loading / Changing to Disc 4
* Disc Slot: `4` (`0x04`)
* Status: Loading / Changing Disc (`0x0D` &rarr; maps to `"Loading"`)

**Raw Hex Wire Frame (16 bytes):**
```
5A A5 0B 97 04 3F 00 01 00 00 00 00 0D 00 00 EA
```

---

### Example 5: In-Dash CD Ejected / No Disc Present
* Disc Slot: `1` (`0x01`)
* Discs Loaded: `0` (`0x00`)
* Status: Eject (`0x0C`)

**Raw Hex Wire Frame (16 bytes):**
```
5A A5 0B 97 01 00 00 00 00 00 00 00 0C 00 00 BE
```

---

### Example 6: Ground Truth Vehicle Log Vector (`dump_2026-10-10_11-12-22.log`)
* Context: RD4 Single In-Dash CD, Track 3 of 12, 03:12 Elapsed, Playing:
  - CAN `0x165` (dlc 4): `C8 C0 20 00` &rarr; Source `0x2` (Internal CD)
  - CAN `0x365` (dlc 5): `0C 26 02 00 00` &rarr; Total Tracks = 12 (`0x0C`)
  - CAN `0x3A5` (dlc 6): `03 03 19 03 0C 00` &rarr; Track 3, Playing, 03 min 12 sec
* Disc Slot: `0` (`0x00` - single drive)
* Discs Loaded: `0` (`0x00` - no changer magazine)
* Format: Audio CD (`0x00`)
* Track: `3` &rarr; `0x03 0x00` (`uint16_le`)
* Elapsed: `3 min 12 sec` &rarr; `0x03 0x0C`
* Modes: Intro/Repeat/Random OFF &rarr; `0x00`
* Status: Playing (`0x02`)
* Total Tracks: `12` &rarr; `0x0C 0x00` (`uint16_le`)

**Raw Hex Wire Frame (16 bytes):**
```
5A A5 0B 97 00 00 00 03 00 03 0C 00 02 0C 00 C1
```
*Checksum check:* `(0x0B + 0x97 + 0x00 + 0x00 + 0x00 + 0x03 + 0x00 + 0x03 + 0x0C + 0x00 + 0x02 + 0x0C + 0x00) - 1 = 0x0C2 - 1 = 0xC1`.

---

## 8. Timing, Rate Limiting & Transmission Policy

1. **Periodic Refresh:**
   * When CD audio is actively playing, transmit `Cmd 0x97` once per second (`1.0 Hz`) to increment the elapsed seconds display on the Head Unit.
2. **Immediate Event-Driven Dispatch:**
   * Transmit `Cmd 0x97` **immediately** upon detecting:
     * Track Skip (Next / Prev track button pressed).
     * Play/Pause toggle.
     * Disc selection change.
     * Disc eject or insertion.
3. **Audio Source Switching:**
   * When switching to CD mode:
     1. Transmit `Cmd 0x84` with `Data[0] = 0x30` (or `0x31`) and `station = "CD      "`.
     2. Wait 50 ms.
     3. Transmit `Cmd 0x97` with current playback state.

---

## 9. Testing & Validation Workflow

### 9.1 Using the Python Test Tool (`send_peugeot_radio.py`)

The test suite includes `scenarios/send_peugeot_radio.py` configured to transmit CD frames:

```bash
# 1. Inspect raw hex bytes without hardware (Dry-run):
python3 scenarios/send_peugeot_radio.py \
  --dry-run \
  --cdc \
  --cdc-disc 1 \
  --cdc-track 5 \
  --cdc-min 2 \
  --cdc-sec 35 \
  --cdc-total 18 \
  --cdc-status 2

# 2. Transmit to physical Head Unit over USB-UART:
python3 scenarios/send_peugeot_radio.py \
  --port /dev/ttyUSB0 \
  --baud 38400 \
  --cdc \
  --cdc-disc 1 \
  --cdc-track 5 \
  --cdc-min 2 \
  --cdc-sec 35 \
  --cdc-total 18 \
  --cdc-status 2

# 3. Simulate CDC with 6 loaded discs and Track 12 playing:
python3 scenarios/send_peugeot_radio.py \
  --port /dev/ttyUSB0 \
  --cdc \
  --cdc-disc 3 \
  --cdc-discs-mask 0x3F \
  --cdc-track 12 \
  --cdc-min 0 \
  --cdc-sec 45 \
  --cdc-total 24 \
  --cdc-status 2

# 4. Transmit via ADB shell injection:
python3 scenarios/send_peugeot_radio.py \
  --adb \
  --adb-device-port /dev/ttyS1 \
  --cdc \
  --cdc-disc 1 \
  --cdc-track 5 \
  --cdc-min 2 \
  --cdc-sec 35 \
  --cdc-total 18 \
  --cdc-status 2
```

### 9.2 Android Logcat Verification
Monitor how `com.qf.vehicle` parses and routes the incoming frame:

```bash
adb logcat -v time -s PeugeotDataParser:D CarDataChannel:D OriginalMediaPlayer:D
```

Expected log output on valid packet reception:
```text
PeugeotDataParser: parseCarMediaState: disc=1, track=5/18, time=02:35, status=3
OriginalMediaPlayer: updateMedia: track=5/18, duration=02:35, workMode=Play
```

---

## 10. Summary Checklist for Firmware Developers

- [ ] **Baud Rate:** Set UART to `38400 baud`, 8 data bits, no parity, 1 stop bit (`8N1`).
- [ ] **Frame Opcode:** Use `0x97` with `LEN = 0x0B` (total wire length: 16 bytes).
- [ ] **Endianness Check:** Ensure Track Number (`Data[3..4]`) and Total Tracks (`Data[9..10]`) are **Little-Endian (`uint16_le`)**.
- [ ] **Play Status Value:** Send `0x02` for **Play**, `0x01` for **Pause**, `0x06` for **Stop**, `0x0D` for **Loading**.
- [ ] **Source Pairing:** Pair CD status with `Cmd 0x84` (`0x30` for internal CD, `0x31` for external CDC).
- [ ] **Single CD Drive Handling:** For internal CD drive, set `Data[0] = 0x01` and `Data[1] = 0x01` (or `0x00` when ejected).
- [ ] **Rate Limiting:** Transmit 1 Hz periodic during active playback, plus immediately on event changes.

---

## 11. RD4 Audio Source Routing: Virtual CDC (Mode 1) & Line In 1 / AUX 1 (Mode 2)

Android Head Unit audio routes through RD4 either via **Virtual CD Changer (CDC, `0x31`)** (`PSA_VIRTUAL_CDC_ENABLED=1`, Mode 1) or **Line In 1 / AUX 1 (`0x40`)** (Quadlock Part B Pins 4, 10, 11, Mode 2). During active radio OFF (`0x165 B0[7] == 0`), `0x225`/`0x3A5` updates are suppressed, and `0x0A4` RadioText ISO-TP Flow Control uses **`0x09F`** (not `0x0A3`, `10–15 ms` turnaround or `30 00 0A` STmin).

### 11.1 Hiworld Audio Source Routing Downlink (`Cmd 0xAD` & `Cmd 0xA1`)

The Android Head Unit controls RD4 audio source routing via Hiworld `Cmd 0xAD` (`0xA1` only syncs passive tuner state without triggering CDC list):

| SubCmd | Parameter | Command Name | Hiworld Wire Frame | Behavior / Action |
|:---:|:---:|:---|:---|:---|
| **`0x03`** | `0x01` | **Switch to FM/AM Tuner** | `5A A5 02 AD 03 01 B3` | Injects virtual COM2000 stalk `0x21F` (`[0x02, <cnt>, 0x00]`) until RD4 `0x165` confirms Tuner (`< 0x20`). |
| **`0x03`** | `0x02` | **Switch to Internal CD** | `5A A5 02 AD 03 02 B4` | Injects `0x21F` SRC pulses until RD4 `0x165` confirms CD (`0x20`). |
| **`0x03`** | `0x03` | **Switch to Android HU Audio** | `5A A5 02 AD 03 03 B5` | Switches RD4 to **Virtual CDC (`0x31`, Mode 1)** or **Line In 1 / AUX 1 (`0x40`, Mode 2)**. |
| **`0x03`** | `0x04` | **Switch to AUX 1** | `5A A5 02 AD 03 04 B6` | Switches RD4 to **Line In 1 / AUX 1** (`0x40`). |
| **`0x02`** | `0x01` | **Audio Play (CDC / AUX)** | `5A A5 02 AD 02 01 B1` | Marks audio active; switches RD4 to target HU source if not physically overridden. |
| **`0x02`** | `0x00` | **Audio Standby (CDC / AUX)** | `5A A5 02 AD 02 00 B0` | Marks audio standby. |

### 11.2 Closed-Loop Source Arbiter (`psa_source_arbiter.c`)

1. **Event-Driven `0x21F` Pulse & `0x165` Wait (`400–450 ms`):** Each virtual COM2000 `0x21F` SRC pulse (`[0x02, <cnt>, 0x00]`, `60 ms` hold) must monitor authoritative CAN `0x165` event-driven for up to **`400–450 ms`** before retrying (never fixed `<350 ms` open-loop retries).
2. **Switching Suppression (`psa_virtual_cdc_is_switching_in_progress()`):** Suppresses transient `0x165`/`0x125`/`0x84 FF` mute/watchdog leakage (`165#48 C0` / `00 00 00 00`) during active source switching.
3. **Immediate Confirmation:** When target source is reached (`0x31` CDC or `0x40` AUX 1), `canbox-core` emits Hiworld `Cmd 0x84` (and `Cmd 0x97` when `source_mode == 0x31`) to confirm to the Head Unit.
4. **Physical Override Anti-Hijack Policy (`user_override_non_hu`):** When the driver manually presses physical RD4 `SOURCE` or stalk controls away from the HU source, the arbiter enters the 800 ms debounce state and sets `user_override_non_hu = true`, suppressing background `Cmd 0xAD 02 01` packets until the driver returns to the HU source or explicitly sends `Cmd 0xAD SubCmd 0x03`.
