#!/usr/bin/env python3
"""
============================================================
 hbcLock — run_all.py   (combined receiver pipeline)
============================================================
One script that replaces the four-step manual workflow:

    1. serial_rx.py            -> record encrypted ECG  (ESP32 #2, COM4)
    2. psoc_capture_new.py     -> capture HBC UART       (PSoC,    COM5)
    3. demod_key.py            -> demodulate the key
    4. decrypt_plot.py         -> XOR-decrypt + plot ECG

HOW IT WORKS
------------
The ECG recorder (COM4) and the PSoC HBC capture (COM5) run AT THE SAME
TIME in two threads, so one ~2-minute session collects both the encrypted
ECG and the body-coupled key. When both finish, it demodulates the key,
decrypts the ECG, validates it, and shows the final plot.

All of the PSoC capture's live console output (touch detection, frame
status, etc.) is preserved unchanged. ECG progress lines are tagged
[ECG] so the two concurrent streams stay readable.

USAGE
-----
    python run_all.py            # full pipeline (record -> decrypt -> plot)
    python run_all.py --probe    # PSoC touch-probe only (no capture)
============================================================
"""

import csv
import io
import os
import sys
import time
import argparse
import threading
from collections import deque, Counter

import numpy as np
from scipy import signal
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec

# Fix Windows console encoding so Unicode characters display correctly
if sys.platform == 'win32':
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace')
    os.system('chcp 65001 > nul')

# Force live output on Windows (prints were buffering until exit).
try:
    sys.stdout.reconfigure(line_buffering=True)
except Exception:
    pass

import serial   # pyserial


# ══════════════════════════════════════════════════════════
#  CONFIG
# ══════════════════════════════════════════════════════════

# ── ECG recorder (was serial_rx.py) ───────────
ECG_PORT        = 'COM4'        # ESP32 #2 USB port — change to yours
ECG_BAUD        = 921600
ECG_OUTPUT_FILE = 'encrypted_ecg.csv'
ECG_DURATION_S  = 120           # record encrypted ECG for ~2 minutes

# ── PSoC HBC capture (was psoc_capture_new.py) ─
PSOC_PORT        = 'COM5'
PSOC_BAUD        = 115200
PSOC_OUTPUT_FILE = 'hbc_raw.npy'

SYNC = bytes([0xAA, 0xBB, 0xCC])
END  = bytes([0xFF, 0xFE])

ADC_MODE = 'unsigned'           # 'unsigned' (0..255) or 'signed' (int8)

sample_rate = 857143            # firmware default (no banner needed)
buffer_size = 10000

# TOUCH DETECTION (matched-filter on the OOK preamble) — see psoc_capture_new.py
DETECT_SPBS         = (230, 238, 246)
TRIGGER_RATIO       = 1.5       # baseline(~21)*1.5 = ~32; ABS_FLOOR dominates
ABS_FLOOR           = 40.0      # off=~21, on=~75 -> 40 sits cleanly between
FIXED_THRESHOLD     = 40.0      # absolute wmax trigger level; baseline NOT used
USE_FIXED_THRESHOLD = True      # True = ignore baseline (robust)
TRIGGER_FRAMES      = 2
RELEASE_FRAMES      = 5         # consecutive cold reads to confirm RELEASE
RELEASE_WIN         = 3         # short window for responsive release detection
MIN_CAPTURE_FRAMES  = 50
MAX_CAPTURE_FRAMES  = 300
LIFT_PROMPT_S       = 60.0      # after this long, tell the user they can lift
BASELINE_FRAMES     = 8
WINDOW              = 9         # frames per sliding window

# Envelope-builder constants (shared by capture + demod)
ENV_LP_X_BITRATE  = 2.5
BASE_LP_X_BITRATE = 0.2

# ── Key demodulation (was demod_key.py) ───────
KEY_FILE     = 'recovered_key.txt'
SYNC_BYTE    = 0xAA
EXPECTED_KEY = 0xA7             # used ONLY for the success message
SPB_MIN, SPB_MAX, SPB_STEP = 210, 270, 2
PEAK_PCTL    = 85              # correlation percentile that counts as a packet
SHOW_DEMOD_PLOTS = False       # save the demod diagnostic PNG; pop-up only if True

# ── Decrypt + plot (was decrypt_plot.py) ──────
SAMPLE_RATE = 500              # ESP32 ECG sample rate (Hz)
RESULT_IMG  = 'ecg_result.png'
SHOW_FINAL_PLOT = True
# ══════════════════════════════════════════════════════════


# Thread-safe printing so the two concurrent capture streams don't garble.
_print_lock = threading.Lock()
def tprint(*args, **kwargs):
    with _print_lock:
        print(*args, **kwargs)


# ══════════════════════════════════════════════════════════
#  SHARED DSP HELPERS  (preamble matched filter / envelope)
# ══════════════════════════════════════════════════════════

def byte_to_uart_bits(b):
    """8N1 UART waveform for a byte, LSB-first, line idle = 1."""
    return [0] + [(b >> k) & 1 for k in range(8)] + [1]


PRE = (np.array([1, 1] + byte_to_uart_bits(0xAA) + byte_to_uart_bits(0xAA))
       * 2 - 1).astype(np.float64)


def build_envelope(raw, spb):
    """Square -> envelope LPF -> mains-baseline removal -> normalise.

    Returns (env, baseline, clean). Cutoffs are relative to the bit rate
    (1/spb cycles/sample), so the absolute sample rate never enters.
    """
    x = raw.astype(np.float64)
    x = x - np.mean(x)
    sq = x * x

    bcps = 1.0 / spb
    wn_env  = min(ENV_LP_X_BITRATE  * bcps / 0.5, 0.95)
    wn_base = max(BASE_LP_X_BITRATE * bcps / 0.5, 1e-4)

    env = np.sqrt(np.clip(
        signal.sosfiltfilt(signal.butter(4, wn_env, output='sos'), sq), 0, None))
    baseline = signal.sosfiltfilt(signal.butter(2, wn_base, output='sos'), env)

    clean = env - baseline
    clean = clean / (clean.std() + 1e-9)
    return env, baseline, clean


def preamble_score(frame_u8):
    """Peak [AA][AA] matched-filter response over candidate bit periods."""
    raw = frame_u8.astype(np.float64)
    best = 0.0
    for spb in DETECT_SPBS:
        _, _, clean = build_envelope(raw, spb)
        templ = np.repeat(PRE, spb)
        if len(templ) >= len(clean):
            continue
        corr = signal.correlate(clean, templ, mode='valid') / np.sqrt(np.sum(templ**2))
        s = float(corr.max())
        if s > best:
            best = s
    return best


def hf_rms(frame_u8):
    """Old raw-energy metric — kept only as a diagnostic readout."""
    x = frame_u8.astype(np.float32)
    return float(np.sqrt(np.mean(np.diff(x)**2)))


# ══════════════════════════════════════════════════════════
#  PSoC SERIAL FRAMING
# ══════════════════════════════════════════════════════════

def find_sync(ser, sync_pattern, timeout_s=2):
    deadline = time.time() + timeout_s
    window = bytearray(3)
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        window[0] = window[1]; window[1] = window[2]; window[2] = b[0]
        if bytes(window) == sync_pattern:
            return True
    return False


def read_frame(ser):
    if not find_sync(ser, SYNC, timeout_s=2):
        return (None, None, None)
    fc_raw = ser.read(2)
    if len(fc_raw) < 2:
        return (None, None, None)
    psoc_fc = (fc_raw[0] << 8) | fc_raw[1]
    raw_bytes = b''
    remaining = buffer_size
    deadline = time.time() + 3.0
    while remaining > 0 and time.time() < deadline:
        chunk = ser.read(remaining)
        if chunk:
            raw_bytes += chunk
            remaining -= len(chunk)
    if len(raw_bytes) < buffer_size:
        return (None, None, None)
    end_raw = ser.read(2)
    ok = (end_raw == END)
    return (ok, psoc_fc, np.frombuffer(raw_bytes, dtype=np.uint8))


def to_vals(frame_u8):
    if ADC_MODE == 'signed':
        return frame_u8.astype(np.int8).astype(np.float32)
    return frame_u8.astype(np.float32)


def open_psoc_port():
    print(f"\nOpening PSoC {PSOC_PORT} at {PSOC_BAUD} baud...")
    try:
        ser = serial.Serial(PSOC_PORT, PSOC_BAUD, bytesize=serial.EIGHTBITS,
                            parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                            timeout=3)
    except serial.SerialException as e:
        print(f"\nERROR: Cannot open PSoC port - {e}")
        print("  - Check PSOC_PORT, USB cable, and that no other program holds it")
        sys.exit(1)
    ser.reset_input_buffer()
    t = time.time() + 2.0
    while time.time() < t:
        try:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
        except Exception:
            break
        if line.startswith("RATE=") or line.startswith("FRAME=") or line == "READY":
            print(f"  PSoC -> {line}")
            if line == "READY":
                break
    ser.reset_input_buffer()
    return ser


def open_ecg_port():
    print(f"\nOpening ECG {ECG_PORT} at {ECG_BAUD} baud...")
    try:
        ser = serial.Serial(ECG_PORT, ECG_BAUD, timeout=1)
    except serial.SerialException as e:
        print(f"ERROR: Could not open ECG port - {e}")
        sys.exit(1)
    return ser


# ══════════════════════════════════════════════════════════
#  ECG RECORDER THREAD  (was serial_rx.py)
# ══════════════════════════════════════════════════════════

def record_ecg(ser, stop_event, result):
    sample_count   = 0
    next_milestone = 500
    encrypted      = []
    start_time     = time.time()
    try:
        with open(ECG_OUTPUT_FILE, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['sample_index', 'encrypted_byte'])
            tprint(f"[ECG] Recording encrypted ECG to {ECG_OUTPUT_FILE}")
            tprint(f"[ECG] Running for {ECG_DURATION_S} seconds — place electrodes now")

            while (time.time() - start_time) < ECG_DURATION_S and not stop_event.is_set():
                chunk = ser.read(20)
                for byte in chunk:
                    writer.writerow([sample_count, byte])
                    encrypted.append(byte)
                    sample_count += 1
                if sample_count >= next_milestone:
                    tprint(f"[ECG]   {sample_count} samples recorded...")
                    next_milestone += 500
    except Exception as e:
        tprint(f"[ECG] ERROR during recording: {e}")
    finally:
        try:
            ser.close()
        except Exception:
            pass

    result['encrypted'] = encrypted
    result['count']     = sample_count
    tprint(f"[ECG] Done — {sample_count} samples saved to {ECG_OUTPUT_FILE}")


# ══════════════════════════════════════════════════════════
#  PSoC PROBE MODE  (optional, --probe)
# ══════════════════════════════════════════════════════════

def run_probe(ser):
    print("\n" + "=" * 55)
    print("  PROBE MODE - windowed (beat-immune) touch test")
    print("=" * 55)
    print("  'pre'  = this frame's preamble score (oscillates with packet phase)")
    print("  'wmax' = max over last %d frames -> THIS is the real detector" % WINDOW)
    print()
    print("  DO A CLEAN, LABELLED TEST:")
    print("   1. Finger OFF the pad for ~20 s  -> note the wmax range")
    print("   2. Finger ON  the pad for ~20 s  -> note the wmax range")
    print("  Then Ctrl+C and tell me the two wmax ranges.\n")
    win = deque(maxlen=WINDOW)
    wlo, whi = 1e9, -1e9
    try:
        while True:
            ok, fc, frame = read_frame(ser)
            if frame is None:
                print("  ...no frame (check ESP32<->PSoC GND, transmitter running)")
                continue
            pre = preamble_score(frame)
            win.append(pre)
            wmax = max(win)
            if len(win) == WINDOW:
                wlo, whi = min(wlo, wmax), max(whi, wmax)
            fill = "" if len(win) == WINDOW else f"  (filling {len(win)}/{WINDOW})"
            print(f"  pre={pre:6.2f}   wmax={wmax:6.2f}   "
                  f"wmax-range[{wlo:5.1f} .. {whi:5.1f}]{fill}")
    except KeyboardInterrupt:
        print("\n" + "-" * 55)
        print(f"  wmax ranged {wlo:.1f} .. {whi:.1f} across the whole run.")
        print("  Compare YOUR finger-off stretch vs finger-on stretch:")
        print("   - if wmax clearly DROPS when finger is off -> touch gating works,")
        print("     set ABS_FLOOR just above the off-level and you're done.")
        print("   - if wmax stays HIGH even with finger off -> the carrier reaches")
        print("     the PSoC without you (shared ground); software can't see touch")
        print("     and we'll add a real touch sensor instead.")
        ser.close()
        sys.exit(0)


# ══════════════════════════════════════════════════════════
#  PSoC CAPTURE  (was psoc_capture_new.py :: run_capture)
#  — all live prints preserved; returns the captured array
# ══════════════════════════════════════════════════════════

def run_capture(ser, stop_event):
    if USE_FIXED_THRESHOLD:
        threshold = FIXED_THRESHOLD
    else:
        threshold = None
    tprint(f"\n{'-'*55}")
    tprint(f"  Sample rate : {sample_rate:,} SPS    Frame : {buffer_size:,}")
    tprint(f"  ADC mode    : {ADC_MODE}")
    tprint(f"  Detector    : windowed-max preamble score over {WINDOW} frames")
    if USE_FIXED_THRESHOLD:
        tprint(f"  Trigger     : wmax >= {threshold:.0f}   (fixed; baseline NOT used)")
    else:
        tprint(f"  Trigger     : wmax > baseline x{TRIGGER_RATIO} (floor {ABS_FLOOR})")
    tprint(f"{'-'*55}\n")
    tprint(">>> Keep your finger OFF the pad, then TOUCH when prompted <<<\n")

    win    = deque(maxlen=WINDOW)
    relwin = deque(maxlen=RELEASE_WIN)
    baseline = []
    all_samples = []
    frames_ok = frames_corrupt = 0
    hot = cold = 0
    # FILL -> (BASELINE) -> WAITING -> CAPTURING
    state = "FILL"
    if USE_FIXED_THRESHOLD:
        tprint(">>> Waiting for touch... <<<\n")
    t0 = time.time()

    try:
        while True:
            ok, fc, frame = read_frame(ser)
            if frame is None:
                tprint("  ...no frame (check ESP32<->PSoC GND, transmitter running)")
                continue
            pre = preamble_score(frame)
            win.append(pre)
            wmax = max(win)

            if state == "FILL":
                tprint(f"  filling window  pre={pre:6.2f}  wmax={wmax:6.2f}  ({len(win)}/{WINDOW})")
                if len(win) == WINDOW:
                    state = "WAITING" if USE_FIXED_THRESHOLD else "BASELINE"
                continue

            if state == "BASELINE":
                baseline.append(wmax)
                tprint(f"  baseline  wmax={wmax:6.2f}  ({len(baseline)}/{BASELINE_FRAMES})")
                if len(baseline) >= BASELINE_FRAMES:
                    base = float(np.median(baseline))
                    threshold = max(ABS_FLOOR, base * TRIGGER_RATIO)
                    tprint(f"\n  baseline wmax = {base:.2f}   threshold = {threshold:.2f}")
                    tprint(f"\n>>> TOUCH the copper pad to start recording <<<\n")
                    state = "WAITING"
                continue

            if state == "WAITING":
                if wmax >= threshold:
                    hot += 1
                    tprint(f"  waiting   wmax={wmax:6.2f} >= {threshold:.0f}  HOT ({hot}/{TRIGGER_FRAMES})")
                    if hot >= TRIGGER_FRAMES:
                        tprint(f"\n>>> TOUCH DETECTED - recording <<<\n")
                        state = "CAPTURING"
                        cap_start = time.time()
                        lift_prompted = False
                        frames_ok += int(ok); frames_corrupt += int(not ok)
                        all_samples.append(to_vals(frame))
                else:
                    hot = 0
                    tprint(f"  waiting   wmax={wmax:6.2f}  (need >= {threshold:.0f})")
                continue

            if state == "CAPTURING":
                frames_ok += int(ok); frames_corrupt += int(not ok)
                all_samples.append(to_vals(frame))
                n = len(all_samples)
                relwin.append(pre)
                rel_metric = max(relwin)          # responsive: only last few frames
                cold = cold + 1 if rel_metric < threshold else 0
                tag = "COLD" if rel_metric < threshold else "hot "
                tprint(f"  REC {n:3d}/{MAX_CAPTURE_FRAMES}  wmax={wmax:6.2f} {tag}  "
                       f"{'OK ' if ok else 'WARN'}  {time.time()-t0:.1f}s")
                if (not lift_prompted) and (time.time() - cap_start) >= LIFT_PROMPT_S \
                        and n >= MIN_CAPTURE_FRAMES:
                    tprint("\n" + "=" * 55)
                    tprint("  ENOUGH DATA CAPTURED")
                    tprint("  (lift your hand off the pad; recording will stop)")
                    tprint("=" * 55 + "\n")
                    lift_prompted = True
                if cold >= RELEASE_FRAMES and n >= MIN_CAPTURE_FRAMES:
                    tprint("\n>>> Touch released - stopping <<<"); break
                if n >= MAX_CAPTURE_FRAMES:
                    tprint("\n>>> Max frames reached - stopping <<<"); break
    except KeyboardInterrupt:
        tprint("\n>>> Ctrl+C - stopping early <<<")
        stop_event.set()          # also stop the ECG recorder thread

    ser.close()

    tprint("")
    if not all_samples:
        tprint("ERROR: No frames captured during touch")
        tprint("  - If it NEVER triggered: your touched wmax was below the threshold.")
        tprint(f"    Current trigger = {threshold:.0f}. Run --probe, read your ON level,")
        tprint("    and set FIXED_THRESHOLD between your OFF and ON wmax values.")
        return None

    combined = np.concatenate(all_samples)
    np.save(PSOC_OUTPUT_FILE, combined)
    cmin, cmax = float(combined.min()), float(combined.max())
    tprint(f"  Capture range  : {cmin:.0f} to {cmax:.0f}")
    if ADC_MODE == 'unsigned' and cmax >= 250:
        tprint("  WARNING: values near 255 - amplifier clipping the ADC; reduce gain.")
    if ADC_MODE == 'unsigned' and cmax <= 30:
        tprint("  WARNING: very low amplitude - signal may be too weak.")
    if frames_ok + frames_corrupt < MIN_CAPTURE_FRAMES:
        tprint(f"  NOTE: only {frames_ok+frames_corrupt} frames - hold the pad longer.")
    tprint(f"{'='*55}")
    tprint(f"  Capture complete   good {frames_ok}  corrupt {frames_corrupt}")
    tprint(f"  Total samples  : {len(combined):,}")
    tprint(f"  Wall time      : {time.time()-t0:.1f} s")
    tprint(f"  Saved to       : {PSOC_OUTPUT_FILE}")
    tprint(f"{'='*55}")
    return combined


# ══════════════════════════════════════════════════════════
#  KEY DEMODULATION  (was demod_key.py)
# ══════════════════════════════════════════════════════════

def find_bit_period(raw):
    """Sweep SPB; pick the one whose [AA][AA] matched filter is strongest."""
    pre = np.array([1, 1] + byte_to_uart_bits(SYNC_BYTE)
                   + byte_to_uart_bits(SYNC_BYTE)) * 2 - 1
    best = (-np.inf, None, None, None)
    for spb in range(SPB_MIN, SPB_MAX, SPB_STEP):
        _, _, clean = build_envelope(raw, spb)
        templ = np.repeat(pre, spb).astype(np.float64)
        corr = signal.correlate(clean, templ, mode='valid') / np.sqrt(np.sum(templ ** 2))
        score = np.percentile(corr, 99.5)
        if score > best[0]:
            best = (score, spb, corr, clean)
    return best[1], best[2], best[3]


def _decode_key_window(win, spb):
    """Slice one aligned 10-bit key-byte window into a byte (LSB-first, +1 skips start)."""
    byte = 0
    for k in range(8):
        centre = (1 + k) * spb
        lo = int(centre + 0.25 * spb)
        hi = int(centre + 0.75 * spb)
        if hi >= len(win):
            return None
        if win[lo:hi].mean() > 0:
            byte |= (1 << k)
    return byte


def recover_key(clean, spb, corr):
    """Coherent averaging (primary) + per-packet majority vote (cross-check)."""
    peaks, props = signal.find_peaks(corr,
                                     distance=int(18 * spb),
                                     height=np.percentile(corr, PEAK_PCTL))
    heights = corr[peaks]
    KEY_OFFSET_BITS = 2 + 10 + 10      # 2 idle + 2 preamble bytes

    windows = []
    weights = []
    for p, h in zip(peaks, heights):
        st = p + KEY_OFFSET_BITS * spb
        if st < 0 or st + 10 * spb >= len(clean):
            continue
        windows.append(clean[st:st + 10 * spb])
        weights.append(h)

    if not windows:
        return None

    L = min(len(w) for w in windows)
    W = np.array([w[:L] for w in windows])
    wts = np.array(weights)
    wts = wts / wts.sum()

    # PRIMARY: correlation-weighted coherent average, then a single decode
    avg_win = (W * wts[:, None]).sum(axis=0)
    key_coherent = _decode_key_window(avg_win, spb)

    # CROSSCHECK: per-packet hard vote
    votes = [b for b in (_decode_key_window(w, spb) for w in W) if b is not None]
    counter = Counter(votes)
    key_vote, n_top = counter.most_common(1)[0]
    runner = counter.most_common(2)
    margin = (n_top / runner[1][1]) if len(runner) > 1 else float('inf')

    # how much of the noise actually averaged out (DSP-headroom diagnostic)
    off_single = np.mean([w[:int(0.5 * spb)].std() for w in W])
    off_avg = avg_win[:int(0.5 * spb)].std()
    noise_drop = off_single / (off_avg + 1e-9)
    ideal_drop = np.sqrt(len(W))

    return {
        'key_coherent': key_coherent,
        'key_vote': key_vote,
        'agree': key_coherent == key_vote,
        'vote_share': n_top / len(votes) * 100,
        'margin': margin,
        'n_packets': len(peaks),
        'n_used': len(W),
        'counter': counter,
        'noise_drop': noise_drop,
        'ideal_drop': ideal_drop,
    }


def demodulate_key(raw):
    print("\n" + "=" * 60)
    print("  hbcLock - HBC Key Demodulation  (coherent avg + vote)")
    print("=" * 60)

    raw = np.asarray(raw, dtype=np.float64)
    print(f"\n[LOAD] {len(raw):,} samples")
    print(f"       range {raw.min():.0f}..{raw.max():.0f}  "
          f"mean {raw.mean():.1f}  std {raw.std():.1f}")
    if raw.max() >= 250 and raw.mean() > 90:
        print("       NOTE: clipping at 255 + mid-rail bias -> separate-ground "
              "capture, low SNR. Demodulation engaged.")

    print("\n[1] Searching bit period (matched filter over SPB)...")
    spb, corr, clean = find_bit_period(raw)
    print(f"    SPB = {spb} samples/bit")
    print(f"    (~1000 baud if effective rate ~{spb*1000:,} SPS; the reported "
          f"857143 is the ADC's theoretical, not achieved, rate)")

    print("[2] Envelope + mains removal done inside the search.")
    print("[3] Preamble sync -> coherent averaging (primary) + vote (cross-check)...")
    r = recover_key(clean, spb, corr)
    if r is None:
        print("    ERROR: no packets detected - signal too weak.")
        return None, None, None, None, None

    key = r['key_coherent']
    counter = r['counter']

    print(f"    Packets found  : {r['n_packets']}  (used {r['n_used']})")
    print(f"\n    {'='*48}")
    print(f"    KEY (coherent avg) : 0x{r['key_coherent']:02X}")
    print(f"    KEY (packet vote)  : 0x{r['key_vote']:02X}   "
          f"share {r['vote_share']:.0f}%, margin {r['margin']:.1f}x")
    if r['agree']:
        print(f"    -> BOTH AGREE on 0x{key:02X}  (trustworthy)")
    else:
        print(f"    -> METHODS DISAGREE - marginal SNR, treat result with caution")
        print(f"       (recapture, or improve the front end)")
    print(f"    {'='*48}")
    print(f"    DSP headroom check : averaging cut OFF-noise {r['noise_drop']:.1f}x "
          f"(ideal {r['ideal_drop']:.1f}x if noise were random)")
    print(f"       low ratio => most residual noise is correlated/in-band,")
    print(f"       which no further DSP can remove - the rest is a hardware fix.")
    print("    Top vote candidates:")
    for val, cnt in counter.most_common(5):
        bar = '#' * int(cnt / max(r['n_used'], 1) * 30)
        print(f"      0x{val:02X}  {cnt:3d}x  {bar}")

    with open(KEY_FILE, 'w') as f:
        f.write(f"0x{key:02X}")
    print(f"\n    Key saved -> {KEY_FILE}")
    if key == EXPECTED_KEY:
        print(f"    (matches the known test key 0x{EXPECTED_KEY:02X})")

    return key, r, spb, corr, clean


def make_demod_plots(raw, spb, corr, clean, key, conf, margin):
    print("\n[4] Demod diagnostic plot...")
    raw = np.asarray(raw, dtype=np.float64)
    env, baseline, _ = build_envelope(raw, spb)
    show_n = min(12000, len(raw))
    t = np.arange(show_n)

    fig, ax = plt.subplots(4, 1, figsize=(16, 11))
    fig.suptitle(f"hbcLock demod  |  SPB={spb}  |  KEY=0x{key:02X}  "
                 f"|  vote {conf:.0f}%  margin {margin:.1f}x", fontsize=12)

    ax[0].plot(t, raw[:show_n], color='#888', lw=0.4)
    ax[0].set_title("Raw ADC (note clipping at 0/255 in separate-ground)")

    ax[1].plot(t, env[:show_n], color='#378ADD', lw=0.6, label='envelope (x^2 + LP)')
    ax[1].plot(t, baseline[:show_n], color='#E24B4A', lw=1.0, label='mains baseline')
    ax[1].legend(fontsize=8); ax[1].set_title("Envelope detection + tracked baseline")

    ax[2].plot(t, clean[:show_n], color='#534AB7', lw=0.6)
    ax[2].axhline(0, color='k', lw=0.5)
    ax[2].set_title("Baseline-removed envelope (sliced into bits)")

    cn = min(len(corr), show_n)
    ax[3].plot(np.arange(cn), corr[:cn], color='#1D9E75', lw=0.6)
    pk, _ = signal.find_peaks(corr, distance=int(18 * spb),
                              height=np.percentile(corr, PEAK_PCTL))
    pk = [p for p in pk if p < cn]
    ax[3].plot(pk, corr[pk], 'rx', ms=8, label='[AA][AA] packet starts')
    ax[3].legend(fontsize=8)
    ax[3].set_title("Preamble matched-filter output")
    ax[3].set_xlabel("sample")

    for a in ax:
        a.grid(True, alpha=0.2)
    plt.tight_layout()
    out = 'demodulation_stages.png'
    plt.savefig(out, dpi=140, bbox_inches='tight')
    print(f"    Saved -> {out}")
    if SHOW_DEMOD_PLOTS:
        plt.show()
    else:
        plt.close(fig)


# ══════════════════════════════════════════════════════════
#  DECRYPT + PLOT  (was decrypt_plot.py)
# ══════════════════════════════════════════════════════════

def decrypt_and_plot(key, encrypted):
    print("\n" + "=" * 55)
    print("  hbcLock — ECG Decryption and Verification")
    print("=" * 55)

    if not encrypted:
        print("    ERROR: no encrypted ECG samples to decrypt.")
        return

    print(f"\n[1] Using recovered key 0x{key:02X}  ({key} decimal)")

    print(f"\n[2] Encrypted ECG : {len(encrypted):,} samples")
    print(f"    Duration : {len(encrypted)/SAMPLE_RATE:.1f} seconds")
    print(f"    Enc range: {min(encrypted)} to {max(encrypted)}")

    # ── Decrypt ──
    print(f"\n[3] Decrypting with key 0x{key:02X}...")
    decrypted = [b ^ key for b in encrypted]
    print(f"    Dec range: {min(decrypted)} to {max(decrypted)}")

    # ── Validate (real signal-quality check) ──
    print(f"\n[4] Signal-quality validation...")
    dec_np = np.array(decrypted, dtype=float)

    # (a) Lag-1 autocorrelation
    d0 = dec_np[:-1] - dec_np[:-1].mean()
    d1 = dec_np[1:]  - dec_np[1:].mean()
    denom = np.sqrt(np.sum(d0**2) * np.sum(d1**2)) + 1e-10
    autocorr = float(np.sum(d0 * d1) / denom)

    # (b) Normalised sample entropy
    hist, _ = np.histogram(decrypted, bins=256, range=(0, 256))
    p = hist / hist.sum()
    p = p[p > 0]
    entropy = -np.sum(p * np.log2(p))
    norm_entropy = entropy / 8.0

    print(f"    Lag-1 autocorrelation : {autocorr:+.3f}  "
          f"(near 1 = smooth waveform, near 0 = noise)")
    print(f"    Normalised entropy    : {norm_entropy:.3f}  "
          f"(low = structured, ~1.0 = random)")

    looks_like_ecg = (autocorr > 0.5) and (norm_entropy < 0.95)
    if looks_like_ecg:
        print(f"    ✓ Decrypted signal has waveform structure — key plausible")
        valid_color = '#1D9E75'
        valid_text  = f'Key 0x{key:02X}: waveform recovered (autocorr={autocorr:.2f})'
    else:
        print(f"    ✗ Decrypted signal looks like noise — key likely WRONG")
        print(f"      Re-check demodulation output / body contact")
        valid_color = '#E24B4A'
        valid_text  = f'Key 0x{key:02X}: NO structure (autocorr={autocorr:.2f}) — suspect'

    # ── Build arrays ──
    time_axis = [i / SAMPLE_RATE for i in range(len(decrypted))]
    enc_arr   = np.array(encrypted, dtype=float) - 128.0
    dec_arr   = np.array(decrypted, dtype=float) - 128.0

    # ── Plot ──
    print(f"\n[5] Generating plot...")
    fig = plt.figure(figsize=(16, 11))
    fig.suptitle(
        f'hbcLock ECG Decryption Result  |  Key: 0x{key:02X}  |  '
        f'{len(encrypted)} samples @ {SAMPLE_RATE}Hz',
        fontsize=12
    )
    gs = gridspec.GridSpec(3, 1, hspace=0.45)

    # Panel 1 — encrypted (full recording)
    ax1 = fig.add_subplot(gs[0])
    ax1.plot(time_axis, enc_arr, color='#E24B4A', lw=0.6,
             label='Encrypted ECG (received over BLE)')
    ax1.set_title('Encrypted ECG — received over BLE from ESP32 #1')
    ax1.set_ylabel('Amplitude (counts)')
    ax1.legend(loc='upper right', fontsize=9)
    ax1.grid(True, alpha=0.25)

    # Panel 2 — decrypted (full recording)
    ax2 = fig.add_subplot(gs[1])
    ax2.plot(time_axis, dec_arr, color='#1D9E75', lw=0.6,
             label='Decrypted ECG (using body-coupled key)')
    ax2.set_title('Decrypted ECG — recovered using HBC key from PSoC')
    ax2.set_ylabel('Amplitude (counts)')
    ax2.legend(loc='upper right', fontsize=9)
    ax2.grid(True, alpha=0.25)

    # Panel 3 — overlay zoom (skip electrode-settling period)
    zoom_start = min(int(40 * SAMPLE_RATE), len(time_axis) - 1)
    zoom_end   = min(int(42 * SAMPLE_RATE), len(time_axis))
    ax3 = fig.add_subplot(gs[2])
    ax3.plot(time_axis[zoom_start:zoom_end], enc_arr[zoom_start:zoom_end],
             color='#E24B4A', lw=0.9, alpha=0.75, label='Encrypted')
    ax3.plot(time_axis[zoom_start:zoom_end], dec_arr[zoom_start:zoom_end],
             color='#1D9E75', lw=0.9, alpha=0.95, label='Decrypted')
    ax3.set_title('Overlay — 2 s zoom (skips electrode-settling, shows live ECG)')
    ax3.set_xlabel('Time (seconds)')
    ax3.set_ylabel('Amplitude (counts)')
    ax3.legend(loc='upper right', fontsize=9)
    ax3.grid(True, alpha=0.25)

    # Annotate validation result
    fig.text(0.99, 0.01, valid_text, ha='right', va='bottom',
             fontsize=10, color=valid_color, fontweight='bold')

    plt.savefig(RESULT_IMG, dpi=150, bbox_inches='tight')
    print(f"    Saved → {RESULT_IMG}")
    if SHOW_FINAL_PLOT:
        plt.show()


# ══════════════════════════════════════════════════════════
#  MAIN
# ══════════════════════════════════════════════════════════

def main():
    ap = argparse.ArgumentParser(description="hbcLock combined receiver pipeline")
    ap.add_argument('--probe', action='store_true',
                    help="PSoC touch-probe only (no capture / decrypt)")
    args = ap.parse_args()

    print("=" * 55)
    print("  hbcLock — run_all.py  (record + demod + decrypt + plot)")
    print("=" * 55)

    if args.probe:
        ser = open_psoc_port()
        run_probe(ser)
        return

    # Open both ports up front so a missing device fails fast.
    ecg_ser  = open_ecg_port()
    psoc_ser = open_psoc_port()

    print("\n" + "=" * 55)
    print("  Starting CONCURRENT capture:")
    print(f"   - ECG  (encrypted) on {ECG_PORT} for {ECG_DURATION_S}s — place electrodes")
    print(f"   - PSoC (HBC key)   on {PSOC_PORT} — touch the copper pad")
    print("=" * 55 + "\n")

    ecg_result = {}
    stop_event = threading.Event()
    ecg_thread = threading.Thread(target=record_ecg,
                                  args=(ecg_ser, stop_event, ecg_result),
                                  daemon=True)
    ecg_thread.start()

    # PSoC capture runs in the foreground (all of its prints preserved).
    combined = run_capture(psoc_ser, stop_event)

    # ECG keeps recording until its full duration; wait for it to finish.
    if ecg_thread.is_alive():
        tprint("\n[ECG] PSoC capture finished — waiting for ECG recording to complete...")
    ecg_thread.join()

    encrypted = ecg_result.get('encrypted', [])

    # ── Demodulate the key ──
    if combined is None or len(combined) == 0:
        print("\nNo HBC frames captured — cannot recover key. Stopping.")
        return

    key, r, spb, corr, clean = demodulate_key(combined)
    if key is None:
        print("\nKey demodulation failed — cannot decrypt. Stopping.")
        return

    make_demod_plots(combined, spb, corr, clean, key, r['vote_share'], r['margin'])

    # ── Decrypt + final plot ──
    decrypt_and_plot(key, encrypted)

    print("\n" + "=" * 55)
    print("  DONE")
    print("=" * 55)


if __name__ == '__main__':
    main()