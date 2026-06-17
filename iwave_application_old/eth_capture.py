#!/usr/bin/env python3
"""
Ethernet frame logger into rolling BLF files.
- Safe flush/close
- Rolling files by size
- Custom trigger file
"""
import socket
import argparse
import threading
import queue
import os
import time
import sys
import traceback
import can

DEFAULT_MAX_SIZE_MB = 1024
DEFAULT_QUEUE_SIZE = 10000

# ----------------- Safe flush / close helpers ----------------- #
def safe_flush_logger(logger):
    if logger is None:
        return
    try:
        flush_fn = getattr(logger, "flush", None)
        if callable(flush_fn):
            flush_fn()
            return
    except Exception:
        pass
    for attr in ("file", "fh", "stream", "_file", "logfile", "fileobj", "fd"):
        fileobj = getattr(logger, attr, None)
        if fileobj is None:
            continue
        try:
            if hasattr(fileobj, "flush") and callable(fileobj.flush):
                fileobj.flush()
            fileno = getattr(fileobj, "fileno", None)
            if callable(fileno):
                try:
                    os.fsync(fileno())
                except Exception:
                    pass
            return
        except Exception:
            continue
    print("[WARN] safe_flush_logger: no flush method found (best-effort only).")

def safe_close_logger(logger):
    if logger is None:
        return
    try:
        safe_flush_logger(logger)
    except Exception:
        pass
    try:
        close_fn = getattr(logger, "close", None)
        if callable(close_fn):
            close_fn()
            return
    except Exception:
        pass
    try:
        exit_fn = getattr(logger, "__exit__", None)
        if callable(exit_fn):
            exit_fn(None, None, None)
            return
    except Exception:
        pass
    print("[WARN] safe_close_logger: could not explicitly close logger (best-effort).")

# ----------------- Trigger monitor ----------------- #
def monitor_trigger(stop_event, trigger_file):
    while not stop_event.is_set():
        try:
            if os.path.exists(trigger_file):
                with open(trigger_file, "r") as f:
                    content = f.read().strip().lower()
                if content == "stop":
                    print(f"[INFO] 'stop' command received via {trigger_file}.")
                    stop_event.set()
                    try:
                        os.remove(trigger_file)
                    except Exception as e:
                        print(f"[WARN] Couldn't remove trigger file: {e}")
                    break
        except Exception as e:
            print(f"[ERROR] Reading trigger file: {e}")
        time.sleep(1)

# ----------------- Ethernet frame receiver ----------------- #
def receive_eth_frames(iface, q, stop_event):
    try:
        raw_sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.ntohs(0x0003))
        raw_sock.bind((iface, 0))
        print(f"[INFO] Listening on {iface}")
    except Exception as e:
        print(f"[ERROR] Could not open raw socket on {iface}: {e}")
        return

    while not stop_event.is_set():
        try:
            frame, _ = raw_sock.recvfrom(65535)
            try:
                q.put(frame, timeout=0.5)
            except queue.Full:
                print("[WARN] Message queue full, dropping Ethernet frame.")
        except Exception as e:
            print(f"[ERROR] Ethernet receive error: {e}")
            break

# ----------------- Writer thread ----------------- #
def writer_thread_func(base_name, q, stop_event, max_size_bytes):
    index = 0
    def tmp_name(idx):
        return f"{base_name}_{idx}.blf.tmp"
    def final_name(idx):
        return f"{base_name}_{idx}.blf"

    current_tmp = tmp_name(index)
    current_final = final_name(index)
    logger = None

    try:
        parent = os.path.dirname(os.path.abspath(current_tmp))
        if parent and not os.path.exists(parent):
            os.makedirs(parent, exist_ok=True)

        logger = can.BLFWriter(current_tmp)
        print(f"[INFO] Started writer -> {current_tmp}")

        last_size_check = time.time()

        while not stop_event.is_set() or not q.empty():
            try:
                frame = q.get(timeout=0.5)
                msg = can.Message(
                    arbitration_id=0x100000,
                    is_extended_id=True,
                    data=frame[:64]  # truncate or split if > 64 bytes
                )
                try:
                    logger.on_message_received(msg)
                except Exception as e:
                    print(f"[ERROR] Writing frame to BLF: {e}")
            except queue.Empty:
                pass

            now = time.time()
            if now - last_size_check >= 1:
                last_size_check = now
                try:
                    size = os.path.getsize(current_tmp) if os.path.exists(current_tmp) else 0
                except Exception:
                    size = 0

                if size >= max_size_bytes:
                    print(f"[INFO] Max size reached ({size} >= {max_size_bytes}). Rotating {current_tmp} -> {current_final}")
                    safe_close_logger(logger)
                    try:
                        os.replace(current_tmp, current_final)
                    except Exception as e:
                        print(f"[ERROR] Rename failed: {e}")
                    index += 1
                    current_tmp = tmp_name(index)
                    current_final = final_name(index)
                    logger = can.BLFWriter(current_tmp)
                    print(f"[INFO] Started new writer -> {current_tmp}")

                safe_flush_logger(logger)

    except Exception as e:
        print(f"[ERROR] Writer thread exception: {e}")
        traceback.print_exc()
    finally:
        if logger is not None:
            safe_close_logger(logger)
        if os.path.exists(current_tmp):
            try:
                os.replace(current_tmp, current_final)
                print(f"[INFO] Finalized file {current_final}")
            except Exception as e:
                print(f"[ERROR] Could not finalize {current_tmp} -> {current_final}: {e}")

# ----------------- CLI ----------------- #
def parse_args():
    p = argparse.ArgumentParser(description="Ethernet frame logger to rolling BLF files")
    p.add_argument("--interfaces", required=True, help="Comma-separated Ethernet interfaces (e.g., eth0,eth1)")
    p.add_argument("--output", required=True, help="Base output name (e.g., /logs/ethcap)")
    p.add_argument("--max-size", type=int, default=DEFAULT_MAX_SIZE_MB,
                   help=f"Max file size in MB before rotating (default {DEFAULT_MAX_SIZE_MB})")
    p.add_argument("--queue-size", type=int, default=DEFAULT_QUEUE_SIZE,
                   help=f"Message queue max size (default {DEFAULT_QUEUE_SIZE})")
    p.add_argument("--trigger-file", type=str, default="/tmp/eth_logger.trigger",
                   help="Trigger file to stop logger (default /tmp/eth_logger.trigger)")
    return p.parse_args()

# ----------------- Main ----------------- #
def main():
    args = parse_args()
    interfaces = [i.strip() for i in args.interfaces.split(",") if i.strip()]
    if not interfaces:
        print("[ERROR] No interfaces provided")
        sys.exit(1)

    msg_queue = queue.Queue(maxsize=args.queue_size)
    stop_event = threading.Event()
    threads = []

    trigger_thread = threading.Thread(target=monitor_trigger, args=(stop_event, args.trigger_file), daemon=True)
    trigger_thread.start()

    for iface in interfaces:
        t = threading.Thread(target=receive_eth_frames, args=(iface, msg_queue, stop_event), daemon=True)
        t.start()
        threads.append(t)

    writer_thread = threading.Thread(target=writer_thread_func, args=(args.output, msg_queue, stop_event, args.max_size * 1024 * 1024))
    writer_thread.start()

    try:
        for t in threads:
            t.join()
        writer_thread.join()
    except KeyboardInterrupt:
        print("[INFO] KeyboardInterrupt received — stopping.")
        stop_event.set()
        for t in threads:
            t.join(timeout=1)
        writer_thread.join(timeout=5)

    print("[INFO] Ethernet logger stopped cleanly.")

if __name__ == "__main__":
    main()

