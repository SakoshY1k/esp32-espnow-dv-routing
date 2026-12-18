from machine import Pin, I2C
import struct
import espnow
import time
import binascii
import cryptolib
from keys import keychain
import math
import random
import _thread
import network

# ---- config ----
DEVICE_ID   = 8
SENSOR_NAME = "MPU6050"
SENSOR_CODE = 5
MODE        = "dv"
RUN_ID      = 3

CHANNEL      = 1
VERSION      = 1
KEY_ID       = 1
TX_POWER_DBM = 2

WARMUP_MS = 60000
RUN_MS    = 300000
DRAIN_MS  = 60000

ADV_INTERVAL_MS     = 5000
DATA_INTERVAL_MS    = 10000 
SAMPLE_WINDOW_MS    = 2000
SAMPLE_PERIOD_MS    = 10
NEIGHBOR_TIMEOUT_MS = 15000
CACHE_TIMEOUT_MS    = 60000
RSS_THRESHOLD       = -85.0
EMA_ALPHA           = 0.3
SWITCH_MARGIN_DB    = 5.0
INITIAL_TTL         = 10
MAX_QUEUE_LEN       = 20
MAX_CACHE_LEN       = 200
FLOOD_DELAY_MS      = (50, 150)


# ---- constants ----
SENDING_MODE  = 1 if MODE == "dv" else 2
BCAST_ID      = 0xFF
NONE          = 0xFF
BCAST_MAC     = b'\xff' * 6
MSG_TYPE_ADV  = 0x00
MSG_TYPE_DATA = 0x02
MAX_FRAME_LEN = 250

CRC_FORMAT      = '>I'
ADV_FORMAT      = '>BBBBB'
PACKET_FORMAT   = '>BBBHBBf'
RECV_HDR_FORMAT = '>BBBHBB'
OH_FORMAT       = '>BBBHI'

CRC_LEN      = struct.calcsize(CRC_FORMAT)
HEADER_LEN   = struct.calcsize(OH_FORMAT)
DATA_HDR_LEN = struct.calcsize(RECV_HDR_FORMAT)

VALID_PACKET_LENS = {
    1: 15,
    2: 11,
    3: 15,
    4: 8,
    5: 11,
}

CTR_FILE     = "ctr.txt"
EVENTS_FILE  = "node%d_events_%s_run%d.csv" % (DEVICE_ID, MODE, RUN_ID)
SUMMARY_FILE = "node%d_summary_%s_run%d.txt" % (DEVICE_ID, MODE, RUN_ID)
CONSOLE_FILE = "node%d_console_%s_run%d.txt" % (DEVICE_ID, MODE, RUN_ID)

# ---- shared state & locks ----
tx_lock    = _thread.allocate_lock()
state_lock = _thread.allocate_lock()
log_lock   = _thread.allocate_lock()
ev_lock    = _thread.allocate_lock()

PARENT_ID = NONE
HOP_COUNT = NONE
SEQUENCE  = 0

running    = True
summarized = False
boot_tick  = time.ticks_ms()
log_buffer = []
sta        = None

dup_cache   = {}
relay_queue = []
neighbors   = {}

# For the report
stats = {
    "generated": 0,
    "acq_fail": 0,
    "drop_noroute": 0,
    "data_tx_own": 0,
    "data_tx_relay": 0,
    "adv_tx": 0,
    "adv_rx": 0,
    "rx_total": 0,
    "drop_noroute_relay": 0,
    "drop_crc": 0,
    "drop_run": 0,
    "drop_malformed": 0,
    "drop_ttl": 0,
    "drop_dup": 0,
    "drop_queue": 0,
    "tx_error": 0,
}


def inc_stat(key):
    with state_lock:
        stats[key] += 1


def jittered(base):
    return base + random.randint(0, base // 10)


# ---- logging (LOGGING.md) ----
def phase_name(now=None):
    if now is None:
        now = time.ticks_ms()
    t = time.ticks_diff(now, boot_tick)
    if t < WARMUP_MS:
        return "WARMUP"
    if t < WARMUP_MS + RUN_MS:
        return "RUN"
    if t < WARMUP_MS + RUN_MS + DRAIN_MS:
        return "DRAIN"
    return "DONE"


def log_event(msg):
    """Console line (human readable); buffered and flushed to CONSOLE_FILE."""
    now = time.ticks_ms()
    line = "[%4ds][%s] %s" % (time.ticks_diff(now, boot_tick) // 1000, phase_name(now), msg)
    print(line)
    with log_lock:
        log_buffer.append(line)


def flush_logs():
    with log_lock:
        if not log_buffer:
            return
        lines = log_buffer[:]
        log_buffer.clear()
    try:
        with open(CONSOLE_FILE, "a") as f:
            for line in lines:
                f.write(line + "\n")
    except OSError as err:
        print("[LOG ERROR] could not write", CONSOLE_FILE, err)


def ev(event, node="", seq="", via="", rssi="", hop="", parent="", info=""):
    """One CSV line per event: t_ms,event,node,seq,via,rssi,hop,parent,info (LOGGING.md)."""
    with ev_lock:
        try:
            with open(EVENTS_FILE, "a") as f:
                f.write("%d,%s,%s,%s,%s,%s,%s,%s,%s\n"
                        % (time.ticks_ms(), event, node, seq, via, rssi, hop, parent,
                           str(info).replace(",", ";")))
        except OSError:
            pass


def init_log_files():
    """Boot truncates the events and console files so two attempts never mix."""
    try:
        with open(EVENTS_FILE, "w") as f:
            f.write("t_ms,event,node,seq,via,rssi,hop,parent,info\n")
        with open(CONSOLE_FILE, "w") as f:
            f.write("# node %d mode=%s run_id=%d start_tx_counter=%d\n"
                    % (DEVICE_ID, MODE, RUN_ID, transmission))
    except OSError as err:
        print("[LOG ERROR] could not create log files:", err)


def write_run_summary(complete=True):
    """key=value summary (LOGGING.md), written once at the end of the drain."""
    with state_lock:
        c = stats.copy()
        p, h = PARENT_ID, HOP_COUNT
    try:
        txp = sta.config("txpower")
    except Exception:
        txp = TX_POWER_DBM
    lines = ["# iot-log format 1",
             "format=1", "device=node", "device_id=%d" % DEVICE_ID, "sensor=" + SENSOR_NAME,
             "mode=" + MODE, "run_id=%d" % RUN_ID,
             "warmup_s=%d" % (WARMUP_MS // 1000), "run_s=%d" % (RUN_MS // 1000),
             "drain_s=%d" % (DRAIN_MS // 1000),
             "adv_interval_s=%d" % (ADV_INTERVAL_MS // 1000),
             "data_interval_s=%d" % (DATA_INTERVAL_MS // 1000),
             "tx_power_dbm=%s" % txp]
    required = ("generated", "acq_fail", "drop_noroute", "data_tx_own", "data_tx_relay", "adv_tx")
    for k in required:
        lines.append("%s=%d" % (k, c.get(k, 0)))
    if MODE == "dv":
        lines += ["final_hop=%d" % h, "final_parent=%d" % p]
    else:
        lines += ["final_hop=", "final_parent="]
    lines += ["%s=%s" % kv for kv in sorted(c.items()) if kv[0] not in required]
    if not complete:
        lines.insert(1, "# INTERRUPTED before the end of the drain - counters are partial")
        lines.append("complete=0")
    try:
        with open(SUMMARY_FILE, "w") as f:
            f.write("\n".join(lines) + "\n")
    except OSError as err:
        print("[LOG ERROR] could not write", SUMMARY_FILE, err)
    for line in lines:
        log_event("SUMMARY " + line)
    log_event("SUMMARY written to " + SUMMARY_FILE)


# ---- tx counter ----
def load_initial_tx_counter():
    try:
        with open(CTR_FILE, "r") as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        with open(CTR_FILE, "w") as f:
            f.write("0")
        return 0


transmission = load_initial_tx_counter()


def get_next_tx_counter():
    """Increments tx_counter and persists it to ctr.txt before every encryption."""
    global transmission
    if transmission >= 0xFFFFFFFF:
        raise RuntimeError("tx_counter exhausted - provision a new key")
    transmission += 1
    try:
        with open(CTR_FILE, "w") as f:
            f.write(str(transmission))
    except OSError as err:
        print("[ERROR] Failed to write ctr.txt:", err)
    return transmission


# ---- AES-128-CTR on top of ECB ----

class AESCTR:
    COUNTER_BLOCK_FORMAT = '>HBI9s'

    def __init__(self, key, device_id, run_id):
        if len(key) != 16:
            raise ValueError("Key must be 16 bytes")
        self.device_id = device_id
        self.run_id = run_id
        self.ecb = cryptolib.aes(key, 1)

    def process(self, data, tx_seq):
        out = bytearray(len(data))
        block_counter = 0
        for i in range(0, len(data), 16):
            counter_block = struct.pack(self.COUNTER_BLOCK_FORMAT, self.run_id, self.device_id,
                                        tx_seq, block_counter.to_bytes(9, 'big'))
            keystream = self.ecb.encrypt(counter_block)
            chunk = data[i:i + 16]
            for j in range(len(chunk)):
                out[i + j] = chunk[j] ^ keystream[j]
            block_counter += 1
        return bytes(out)


def pack_secure_frame(inner_packet):
    tx_counter = get_next_tx_counter()
    header = struct.pack(OH_FORMAT, VERSION, KEY_ID, DEVICE_ID, RUN_ID, tx_counter)
    checksum = binascii.crc32(header + inner_packet) & 0xFFFFFFFF
    cipher = AESCTR(keychain[KEY_ID], DEVICE_ID, RUN_ID)
    return header + cipher.process(inner_packet + struct.pack(CRC_FORMAT, checksum), tx_counter)


def unpack_secure_frame(raw_bytes):
    """Checks length, version, key and run before decrypting; then CRC (Task.md V.A)."""
    if len(raw_bytes) < HEADER_LEN + CRC_LEN + 5 or len(raw_bytes) > MAX_FRAME_LEN:
        inc_stat("drop_malformed")
        return None
    header = raw_bytes[:HEADER_LEN]
    version, key_id, sender_id, run_id, tx_id = struct.unpack(OH_FORMAT, header)
    if version != VERSION or key_id not in keychain:
        inc_stat("drop_malformed")
        return None
    if run_id != RUN_ID:
        inc_stat("drop_run")
        return None
    cipher = AESCTR(keychain[key_id], sender_id, run_id)
    decrypted = cipher.process(raw_bytes[HEADER_LEN:], tx_id)
    inner_packet = decrypted[:-CRC_LEN]
    received_crc = struct.unpack(CRC_FORMAT, decrypted[-CRC_LEN:])[0]
    if received_crc != (binascii.crc32(header + inner_packet) & 0xFFFFFFFF):
        inc_stat("drop_crc")
        log_event("[SECURITY] CRC mismatch from sender %d, tx_counter=%d" % (sender_id, tx_id))
        return None
    return sender_id, inner_packet


def encrypt_and_send(e, inner_packet):
    with tx_lock:
        frame = pack_secure_frame(inner_packet)
        try:
            e.send(BCAST_MAC, frame, False)
        except OSError as err:
            inc_stat("tx_error")
            log_event("[TX ERROR] e.send failed: %s" % err)
            return False
    return True


def send_advertisement(e, hop_count, parent_id):
    inner = struct.pack(ADV_FORMAT, MSG_TYPE_ADV, BCAST_ID, DEVICE_ID, hop_count, parent_id)
    return encrypt_and_send(e, inner)


def send_sensor_data(e, dest_id, seq, value):
    inner = struct.pack(PACKET_FORMAT, MSG_TYPE_DATA, dest_id, DEVICE_ID, seq,
                        INITIAL_TTL - 1, SENSOR_CODE, value)
    return encrypt_and_send(e, inner)


# ---- non-blocking MPU6050 driver ----
class MPU6050:
    PWR_MGMT_1   = 0x6B
    ACCEL_CONFIG = 0x1C
    ACCEL_XOUT_H = 0x3B

    def __init__(self, i2c, addr=0x68):
        self.i2c = i2c
        self.addr = addr
        try:
            self.i2c.writeto_mem(self.addr, self.PWR_MGMT_1, b'\x00')
            time.sleep_ms(100)
            self.i2c.writeto_mem(self.addr, self.ACCEL_CONFIG, b'\x00')
        except OSError as err:
            print("[SENSOR INIT ERROR] Could not wake MPU6050:", err)
        self.raw_to_ms2 = 9.80665 / 16384.0
        self.is_measuring = False
        self.window_start_tick = 0
        self.last_sample_tick = 0
        self.total_magnitude = 0.0
        self.n_samples = 0
        self.i2c_error = False
        self.latest = None
        self.data_ready = False

    def start_measurement(self):
        now = time.ticks_ms()
        self.is_measuring = True
        self.window_start_tick = now
        self.last_sample_tick = time.ticks_add(now, -SAMPLE_PERIOD_MS)
        self.total_magnitude = 0.0
        self.n_samples = 0
        self.i2c_error = False
        self.data_ready = False

    def update(self):
        if not self.is_measuring:
            return
        now = time.ticks_ms()
        if time.ticks_diff(now, self.last_sample_tick) >= SAMPLE_PERIOD_MS:
            self.last_sample_tick = now
            try:
                rx, ry, rz = struct.unpack('>hhh', self.i2c.readfrom_mem(self.addr, self.ACCEL_XOUT_H, 6))
                ax, ay, az = rx * self.raw_to_ms2, ry * self.raw_to_ms2, rz * self.raw_to_ms2
                self.total_magnitude += math.sqrt(ax * ax + ay * ay + az * az)
                self.n_samples += 1
            except OSError:
                self.i2c_error = True
        elapsed = time.ticks_diff(now, self.window_start_tick)
        if elapsed >= SAMPLE_WINDOW_MS:
            self.is_measuring = False
            rate = self.n_samples / (elapsed / 1000.0) if elapsed > 0 else 0.0
            if not self.i2c_error and self.n_samples > 0:
                a_bar = self.total_magnitude / self.n_samples
            else:
                a_bar = -1.0
            self.latest = (a_bar, self.n_samples, rate)
            self.data_ready = True

    def get_reading(self):
        if not self.data_ready:
            return None
        self.data_ready = False
        return self.latest


# ---- routing, neighbor management & validation ----
def cache_add(origin_id, sequence, now):
    key = (origin_id, sequence)
    if key not in dup_cache and len(dup_cache) >= MAX_CACHE_LEN:
        oldest_key, max_age = None, -1
        for k, ts in dup_cache.items():
            age = time.ticks_diff(now, ts)
            if age > max_age:
                max_age, oldest_key = age, k
        if oldest_key is not None:
            del dup_cache[oldest_key]
    dup_cache[key] = now


def _finite(x):
    return not (math.isnan(x) or math.isinf(x))


def is_valid_data_packet(s_code, inner_len, payload_bytes):
    """Exact length per sensor code, finite floats and value ranges (Task.md V)."""
    if VALID_PACKET_LENS.get(s_code) != inner_len:
        return False
    if s_code == 1:
        t, rh = struct.unpack('>ff', payload_bytes)
        return _finite(t) and _finite(rh) and 0.0 <= rh <= 100.0
    if s_code == 2:
        (t,) = struct.unpack('>f', payload_bytes)
        return _finite(t)
    if s_code == 3:
        lon, lat = struct.unpack('>ff', payload_bytes)
        return _finite(lon) and _finite(lat) and -180.0 <= lon <= 180.0 and -90.0 <= lat <= 90.0
    if s_code == 4:
        return payload_bytes[0] in (0, 1)
    if s_code == 5:
        (a,) = struct.unpack('>f', payload_bytes)
        return _finite(a) and a >= 0.0
    return False


def is_eligible_candidate(nbr_id, info, now):
    """Task.md IV rule 1: not stale, known route, not me, not my child, RSS >= threshold."""
    if nbr_id == DEVICE_ID:
        return False
    if time.ticks_diff(now, info["last_seen"]) >= NEIGHBOR_TIMEOUT_MS:
        return False
    if info["hop"] >= 0xFE: 
        return False
    if info["parent"] == DEVICE_ID:
        return False
    if info["rssi_ema"] < RSS_THRESHOLD:
        return False
    return True


def recompute_route(now, trigger):
    """Task.md IV parent selection. Call with state_lock held."""
    global PARENT_ID, HOP_COUNT
    old_parent, old_hop = PARENT_ID, HOP_COUNT

    candidates = [(i, n) for i, n in neighbors.items() if is_eligible_candidate(i, n, now)]
    if not candidates:
        new_id, new_info, new_hop, why = NONE, None, NONE, "no_eligible_candidate"
    else:
        candidates.sort(key=lambda it: (it[1]["hop"], -it[1]["rssi_ema"], it[0]))
        best_id, best_info = candidates[0]
        best_hop = best_info["hop"] + 1
        cur_info = None
        if old_parent in neighbors and is_eligible_candidate(old_parent, neighbors[old_parent], now):
            cur_info = neighbors[old_parent]
        if cur_info is None:
            new_id, new_info, new_hop = best_id, best_info, best_hop
            why = "first_route" if old_parent == NONE else "parent_ineligible"
        elif best_hop < cur_info["hop"] + 1:
            new_id, new_info, new_hop, why = best_id, best_info, best_hop, "shorter_route"
        elif (best_id != old_parent and best_hop == cur_info["hop"] + 1
              and best_info["rssi_ema"] - cur_info["rssi_ema"] > SWITCH_MARGIN_DB):
            new_id, new_info, new_hop, why = best_id, best_info, best_hop, "same_hop_rss_better"
        else:
            new_id, new_info, new_hop, why = old_parent, cur_info, cur_info["hop"] + 1, "hop_update"

    PARENT_ID, HOP_COUNT = new_id, new_hop
    if new_id != old_parent or new_hop != old_hop:
        rss = "-" if new_info is None else "%.1f" % new_info["rssi_ema"]
        log_event("ROUTE parent %d->%d hop %d->%d rss=%s reason=%s (%s)"
                  % (old_parent, new_id, old_hop, new_hop, rss, why, trigger))
        ev("route", node=DEVICE_ID, hop=new_hop, parent=new_id, info=why)


def update_neighbor_from_adv(src_id, adv_hop, adv_parent, raw_rssi, now):
    """Task.md III neighbor table update, EMA smoothing. Call with state_lock held."""
    if src_id == DEVICE_ID:
        return
    if src_id not in neighbors:
        rssi_ema = float(raw_rssi)
        log_event("NEIGHBOR NEW id=%d hop=%d parent=%d rssi=%d" % (src_id, adv_hop, adv_parent, raw_rssi))
    else:
        rssi_ema = EMA_ALPHA * raw_rssi + (1.0 - EMA_ALPHA) * neighbors[src_id]["rssi_ema"]
    neighbors[src_id] = {"hop": adv_hop, "parent": adv_parent, "last_rssi": raw_rssi,
                         "rssi_ema": rssi_ema, "last_seen": now}
    recompute_route(now, "adv from %d" % src_id)


def expire_stale_state(now):
    """Neighbor timeout (route recompute) and dup-cache expiry. Call with state_lock held."""
    expired = [i for i, n in neighbors.items()
               if time.ticks_diff(now, n["last_seen"]) >= NEIGHBOR_TIMEOUT_MS]
    for i in expired:
        del neighbors[i]
        log_event("NEIGHBOR EXPIRED id=%d (no advert for %d s)" % (i, NEIGHBOR_TIMEOUT_MS // 1000))
    if expired and SENDING_MODE == 1:
        recompute_route(now, "expired %s" % expired)
    for key in [k for k, ts in dup_cache.items() if time.ticks_diff(now, ts) >= CACHE_TIMEOUT_MS]:
        del dup_cache[key]


def print_status_report(now):
    """Periodic neighbor table + counters (Task.md III demonstration)."""
    with state_lock:
        cur_parent, cur_hop = PARENT_ID, HOP_COUNT
        rows = [(i, n["hop"], n["parent"], n["last_rssi"], n["rssi_ema"],
                 time.ticks_diff(now, n["last_seen"]) / 1000.0, is_eligible_candidate(i, n, now))
                for i, n in neighbors.items()]
        s = stats.copy()
    rows.sort()
    log_event("TABLE me=%d parent=%d hop=%d nbrs=%d" % (DEVICE_ID, cur_parent, cur_hop, len(rows)))
    for nbr_id, hop, parent, last_r, ema_r, age_s, eligible in rows:
        if nbr_id == cur_parent:
            status = "PARENT"
        elif eligible:
            status = "backup"
        elif hop >= 0xFE:
            status = "no_route"
        elif parent == DEVICE_ID:
            status = "child"
        elif ema_r < RSS_THRESHOLD:
            status = "weak_rss"
        else:
            status = "ineligible"
        log_event("  id=%d hop=%d parent=%d rssi=%d ema=%.1f age=%.1fs %s"
                  % (nbr_id, hop, parent, last_r, ema_r, age_s, status))
    log_event("COUNTERS gen=%d acq_fail=%d noroute=%d own_tx=%d relay_tx=%d adv_tx=%d | "
              "drops: noroute_relay=%d crc=%d run=%d mal=%d dup=%d ttl=%d queue=%d tx_err=%d"
              % (s["generated"], s["acq_fail"], s["drop_noroute"], s["data_tx_own"],
                 s["data_tx_relay"], s["adv_tx"], s["drop_noroute_relay"], s["drop_crc"],
                 s["drop_run"], s["drop_malformed"], s["drop_dup"], s["drop_ttl"],
                 s["drop_queue"], s["tx_error"]))


# ---- receive thread ----
def handle_data(inner_packet, now):
    """Validated, addressed to us (DV) or broadcast (flood): dedup, TTL, enqueue relay."""
    _, _, origin_id, seq, ttl, s_code = struct.unpack(RECV_HDR_FORMAT, inner_packet[:DATA_HDR_LEN])
    payload_bytes = inner_packet[DATA_HDR_LEN:]
    if not is_valid_data_packet(s_code, len(inner_packet), payload_bytes):
        inc_stat("drop_malformed")
        return
    with state_lock:
        if origin_id == DEVICE_ID or (origin_id, seq) in dup_cache:
            stats["drop_dup"] += 1
        elif ttl == 0: 
            stats["drop_ttl"] += 1
        elif len(relay_queue) >= MAX_QUEUE_LEN:
            stats["drop_queue"] += 1
        else:
            cache_add(origin_id, seq, now) 
            delay = random.randint(FLOOD_DELAY_MS[0], FLOOD_DELAY_MS[1]) if SENDING_MODE == 2 else 0
            relay_queue.append((time.ticks_add(now, delay), origin_id, seq, ttl, s_code, payload_bytes))


def process_message(e):
    last_timeout_check = time.ticks_ms()
    while running:
        try:
            host, msg = e.recv(20)
        except OSError:
            host, msg = None, None
        now = time.ticks_ms()

        if msg:
            inc_stat("rx_total")
            result = unpack_secure_frame(msg)
            if result is not None:
                sender_id, inner = result
                msg_type, target_id = inner[0], inner[1]
                if msg_type == MSG_TYPE_ADV:
                    if len(inner) != 5:
                        inc_stat("drop_malformed")
                    elif SENDING_MODE == 1:
                        _, _, src_id, hop, adv_parent = struct.unpack(ADV_FORMAT, inner)
                        rssi = e.peers_table[host][0] if host in e.peers_table else None
                        if src_id != sender_id or target_id != BCAST_ID:
                            inc_stat("drop_malformed")
                        elif rssi is not None:
                            with state_lock:
                                stats["adv_rx"] += 1
                                update_neighbor_from_adv(src_id, hop, adv_parent, rssi, now)
                elif msg_type == MSG_TYPE_DATA:
                    if len(inner) < DATA_HDR_LEN:
                        inc_stat("drop_malformed")
                    elif (SENDING_MODE == 1 and target_id == DEVICE_ID) or \
                         (SENDING_MODE == 2 and target_id == BCAST_ID):
                        handle_data(inner, now)
                else:
                    inc_stat("drop_malformed")

        if time.ticks_diff(now, last_timeout_check) >= 1000:
            last_timeout_check = now
            with state_lock:
                expire_stale_state(now)


# ---- worker thread ----
def generate_sample(e, a_bar, n_samples, rate, now):
    global SEQUENCE
    seq = SEQUENCE
    SEQUENCE = (SEQUENCE + 1) & 0xFFFF
    with state_lock:
        stats["generated"] += 1
        cur_parent = PARENT_ID
        cache_add(DEVICE_ID, seq, now)
    ev("gen", node=DEVICE_ID, seq=seq, info=SENSOR_CODE)
    log_event("GENERATE seq=%d accel=%.3f m/s2 (N=%d, rate=%.1f Hz)" % (seq, a_bar, n_samples, rate))

    if SENDING_MODE == 1 and cur_parent == NONE:
        inc_stat("drop_noroute")
        ev("noroute", node=DEVICE_ID, seq=seq)
        log_event("DROP no route origin=%d seq=%d" % (DEVICE_ID, seq))
        return
    target = cur_parent if SENDING_MODE == 1 else BCAST_ID
    if send_sensor_data(e, target, seq, a_bar):
        inc_stat("data_tx_own")
        log_event("TX DATA seq=%d -> dest=%d" % (seq, target))


def worker_loop(e, mpu):
    global summarized
    start = boot_tick
    gen_start = time.ticks_add(start, WARMUP_MS)
    gen_end = time.ticks_add(gen_start, RUN_MS)
    summary_due = time.ticks_add(gen_end, DRAIN_MS)
    next_adv = start
    next_data = gen_start
    last_status = start
    generating, phase = True, None

    while running:
        now = time.ticks_ms()
        mpu.update()

        cur_phase = phase_name(now)
        if cur_phase != phase:
            phase = cur_phase
            log_event("PHASE %s" % phase)


        if SENDING_MODE == 1 and time.ticks_diff(now, next_adv) >= 0:
            next_adv = time.ticks_add(now, jittered(ADV_INTERVAL_MS))
            with state_lock:
                cur_hop, cur_parent = HOP_COUNT, PARENT_ID
            if send_advertisement(e, cur_hop, cur_parent):
                inc_stat("adv_tx")


        reading = mpu.get_reading()
        if reading is not None:
            a_bar, n_samples, rate = reading
            next_data = time.ticks_add(now, jittered(DATA_INTERVAL_MS))
            if a_bar < 0.0:
                inc_stat("acq_fail")
                ev("acqfail", node=DEVICE_ID)
                log_event("ACQ FAIL MPU6050 read failed (N=%d) - no packet generated" % n_samples)
            else:
                generate_sample(e, a_bar, n_samples, rate, now)


        if generating and not mpu.is_measuring and not mpu.data_ready:
            if time.ticks_diff(gen_end, next_data) <= 0:
                generating = False
                with state_lock:
                    g = stats["generated"]
                log_event("RUN OVER: stopped generating, generated=%d" % g)
            elif time.ticks_diff(now, time.ticks_add(next_data, -SAMPLE_WINDOW_MS)) >= 0:
                mpu.start_measurement()


        due = []
        with state_lock:
            keep = []
            for item in relay_queue:
                (due if time.ticks_diff(now, item[0]) >= 0 else keep).append(item)
            relay_queue[:] = keep
            cur_parent = PARENT_ID
        for _, origin_id, seq, ttl, s_code, payload in due:
            target = cur_parent if SENDING_MODE == 1 else BCAST_ID
            if SENDING_MODE == 1 and target == NONE:
                inc_stat("drop_noroute_relay")
                log_event("DROP no route (relay) origin=%d seq=%d" % (origin_id, seq))
                continue
            hdr = struct.pack(RECV_HDR_FORMAT, MSG_TYPE_DATA, target, origin_id, seq, ttl - 1, s_code)
            if encrypt_and_send(e, hdr + payload):
                inc_stat("data_tx_relay")
                log_event("TX RELAY origin=%d seq=%d -> dest=%d ttl=%d" % (origin_id, seq, target, ttl - 1))


        if not summarized and time.ticks_diff(now, summary_due) >= 0:
            summarized = True
            write_run_summary(True)
            flush_logs()


        if not mpu.is_measuring and time.ticks_diff(now, last_status) >= 5000:
            last_status = now
            print_status_report(now)
            flush_logs()

        time.sleep_ms(2)


def init_node():
    global sta
    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    try:
        sta.disconnect()
    except OSError:
        pass
    sta.config(channel=CHANNEL)
    try:
        sta.config(txpower=TX_POWER_DBM)
    except Exception as err:
        print("[INIT] could not set txpower:", err)

    e = espnow.ESPNow()
    e.active(True)
    try:
        e.add_peer(BCAST_MAC)
    except OSError:
        pass

    i2c = I2C(0, scl=Pin(22), sda=Pin(21), freq=400000)
    devices = i2c.scan()
    print("[INIT] I2C scan:", [hex(d) for d in devices])
    if 0x68 not in devices:
        print("[INIT WARNING] MPU6050 (0x68) NOT found -> every window fails, no own data!")
    return e, MPU6050(i2c)


def main():
    global running, boot_tick
    print("Starting in 3 s... press Ctrl+C now to get the REPL.")
    time.sleep(3)

    e, mpu = init_node()
    boot_tick = time.ticks_ms()
    init_log_files()
    try:
        txp = sta.config("txpower")
    except Exception:
        txp = "?"
    log_event("node %d mode=%s run=%d tx_power=%s dBm, warm-up %d s, then %d s of data, drain %d s, "
              "tx_counter=%d, files: %s %s"
              % (DEVICE_ID, MODE, RUN_ID, txp, WARMUP_MS // 1000, RUN_MS // 1000, DRAIN_MS // 1000,
                 transmission, EVENTS_FILE, SUMMARY_FILE))
    flush_logs()

    _thread.stack_size(8192)
    _thread.start_new_thread(process_message, (e,))
    try:
        worker_loop(e, mpu)
    except KeyboardInterrupt:
        print("\n[STOP] Ctrl+C")
    finally:
        running = False
        time.sleep_ms(50)
        if not summarized:
            write_run_summary(phase_name() == "DONE")
        flush_logs()
        try:
            e.active(False)
        except Exception:
            pass
        print("[STOP] logs saved:", EVENTS_FILE, SUMMARY_FILE, CONSOLE_FILE)


if __name__ == "__main__":
    main()
