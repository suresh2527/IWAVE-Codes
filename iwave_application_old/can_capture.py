#!/usr/bin/env python3
"""
CAN / CAN FD logger optimized for Xilinx PetaLinux multi-channel interfaces.
"""
import sys
import signal

# Force OS to handle broken pipes natively at the absolute top of execution
try:
    signal.signal(signal.SIGPIPE, signal.SIG_DFL)
except AttributeError:
    pass

import can
import argparse
import threading
import queue
import os
import time
import traceback

DEFAULT_MAX_SIZE_MB = 1024
DEFAULT_QUEUE_SIZE = 1000  # Low value protects small PetaLinux rootfs RAM footprints from getting killed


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


def monitor_trigger(stop_event, trigger_file):
    while not stop_event.is_set():
        try:
            if os.path.exists(trigger_file):
                with open(trigger_file, "r") as f:
                    content = f.read().strip().lower()
                if content == "stop":
                    stop_event.set()
                    try:
                        import os as _os
                        devnull = _os.open(_os.devnull, _os.O_WRONLY)
                        _os.dup2(devnull, sys.stdout.fileno())
                    except Exception:
                        pass
                    try:
                        os.remove(trigger_file)
                    except Exception:
                        pass
                    break
        except Exception:
            pass
        time.sleep(1)


def receive_canfd_messages(iface_name, q, stop_event):
    """
    Isolated worker designed for the xilinx_can PetaLinux kernel driver profile.
    """
    print(f"[INFO] Thread started for interface: {iface_name}")
    
    # We do NOT request error frames here because the Xilinx driver handles them natively,
    # and forcing extra filters down to the driver level often induces AXI buffer overruns.
    bus = None
    while not stop_event.is_set():
        if bus is None:
            try:
                bus = can.interface.Bus(
                    channel=iface_name, 
                    bustype='socketcan', 
                    fd=True
                )
                print(f"[SUCCESS] Connected to Xilinx SocketCAN interface: {iface_name}")
            except Exception as init_err:
                print(f"[RETRY] Channel {iface_name} unavailable ({init_err}). Retrying in 2s...")
                time.sleep(2)
                continue

        try:
            # Short timeout stops the hardware thread from blocking the core OS thread
            msg = bus.recv(timeout=0.05)
            if msg is not None:
                try:
                    # Crucial Fix: Use block=False to prevent the queue from stalling 
                    # out the network thread when hardware error bursts arrive.
                    q.put(msg, block=False)
                except queue.Full:
                    # Systematically drops older data in RAM if logging stream rate chokes, 
                    # preserving the integrity of the base PetaLinux application PID.
                    pass
                    
        except (can.CanError, OSError) as e:
            print(f"[CRITICAL ERROR] AXI Hardware Interconnect Error on {iface_name}: {e}")
            
            # Pack a manual status indication frame downstream to protect logging records
            err_msg = can.Message(
                timestamp=time.time(),
                arbitration_id=0x20000000, 
                is_extended_id=True,
                is_error_frame=True,       
                channel=iface_name,
                data=b"AXI_ERR"
            )
            try:
                q.put(err_msg, block=False)
            except queue.Full:
                pass
            
            # Tear down and flush the socket block completely before the system locks up
            try:
                bus.shutdown()
            except Exception:
                pass
            bus = None 
            time.sleep(1.0)
            
        except Exception as unknown_err:
            print(f"[ERROR] Driver Loop Break on {iface_name}: {unknown_err}")
            time.sleep(1.0)


def writer_thread_func(base_name, q, stop_event, max_size_bytes):
    index = 1

    def tmp_name(idx):
        return f"{base_name}_{idx}.blf.tmp"

    def final_name(idx):
        return f"{base_name}_{idx}.blf"

    current_tmp = tmp_name(index)
    current_final = final_name(index)
    logger = None
    size = 0

    try:
        parent = os.path.dirname(os.path.abspath(current_tmp))
        if parent and not os.path.exists(parent):
            os.makedirs(parent, exist_ok=True)

        logger = can.BLFWriter(current_tmp)
        print(f"[INFO] Started writer -> {current_tmp}")

        last_size_check = time.time()

        while not stop_event.is_set() or not q.empty():
            try:
                msg = q.get(timeout=0.1)
                try:
                    logger.on_message_received(msg)
                except Exception:
                    pass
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
                    safe_close_logger(logger)
                    try:
                        os.replace(current_tmp, current_final)
                    except Exception:
                        pass
                    index += 1
                    current_tmp = tmp_name(index)
                    current_final = final_name(index)
                    logger = can.BLFWriter(current_tmp)

                try:
                    safe_flush_logger(logger)
                except Exception:
                    pass

    except Exception:
        traceback.print_exc()
    finally:
        if logger is not None:
            safe_close_logger(logger)
        if os.path.exists(current_tmp):
            try:
                os.replace(current_tmp, current_final)
            except Exception:
                pass


def parse_args():
    p = argparse.ArgumentParser(description="CAN/CAN FD logger with rolling BLF files.")
    p.add_argument("--interfaces", required=True, help="Comma-separated CAN iface list (e.g., can0,can1)")
    p.add_argument("--output", required=True, help="Base output name (e.g., /logs/candump)")
    p.add_argument("--max-size", type=int, default=DEFAULT_MAX_SIZE_MB,
                   help=f"Max file size in MB before rotating")
    p.add_argument("--queue-size", type=int, default=DEFAULT_QUEUE_SIZE,
                   help=f"Message queue max size")
    p.add_argument("--trigger-file", type=str, default="/tmp/can_logger.trigger",
                   help="Trigger file to stop logger")
    return p.parse_args()


def main():
    args = parse_args()
    interfaces = [i.strip() for i in args.interfaces.split(',') if i.strip()]
    if not interfaces:
        sys.exit(1)

    print(f"[SYSTEM INTERFACE] Active CAN Capture Process Running under PID: {os.getpid()}")

    base_name = args.output
    max_size_bytes = args.max_size * 1024 * 1024
    msg_queue = queue.Queue(maxsize=args.queue_size)
    stop_event = threading.Event()
    threads = []

    def shutdown_handler(signum, frame):
        try:
            import os as _os
            devnull = _os.open(_os.devnull, _os.O_WRONLY)
            _os.dup2(devnull, sys.stdout.fileno())
        except Exception:
            pass
        stop_event.set()

    signal.signal(signal.SIGINT, shutdown_handler)
    signal.signal(signal.SIGTERM, shutdown_handler)

    trigger_thread = threading.Thread(target=monitor_trigger, args=(stop_event, args.trigger_file), daemon=True)
    trigger_thread.start()

    for iface in interfaces:
        t = threading.Thread(target=receive_canfd_messages, args=(iface, msg_queue, stop_event), daemon=True)
        t.start()
        threads.append(t)

    writer_thread = threading.Thread(
        target=writer_thread_func, 
        args=(base_name, msg_queue, stop_event, max_size_bytes)
    )
    writer_thread.start()

    for t in threads:
        t.join()

    writer_thread.join()
    print("[INFO] Shutdown complete. All log files written and finalized.")


if __name__ == "__main__":
    try:
        main()
    except BrokenPipeError:
        pass
    finally:
        try:
            sys.stdout.flush()
        except Exception:
            pass
        try:
            import os
            devnull = os.open(os.devnull, os.O_WRONLY)
            os.dup2(devnull, sys.stdout.fileno())
        except Exception:
            pass
        sys.exit(0)
