"""选定变量遥测 CSV：唯一接收者投递，独立线程写盘；不依赖 GUI 历史或设备控制。

保留所有匹配 token 的已通过帧 CRC 的样本，包括重复、无效及解码失败的载荷。
记录起止之间收到的数据，不补造链路已丢失的样本，不提供固件写入功能。
"""
import csv
from dataclasses import asdict
import json
import os
import queue
import struct
import threading
import time

from host_app.core import debug_protocol as debug
from host_app.core.protocol import response_id


class TelemetryCsvRecorder:
    """API: offer_frame(frame, received_ns), snapshot(), close(reason, connection_end)。

    构造时独占创建 CSV 与同名 .json，已有文件一律拒绝覆盖。
    offer_frame 只作筛选和非阻塞投递；满队列停止接受并明确失败，不覆盖旧记录。
    close 在后台操作线程调用，排空已接受数据后返回统计；不在 GUI 主线程等待。
    """
    def __init__(self, path, descriptors, token, project, hz, metadata=None, queue_size=8192):
        self.path = os.path.abspath(os.fspath(path))
        self.metadata_path = self.path + ".json"
        self.descriptors = tuple(descriptors)
        if (not 1 <= len(self.descriptors) <= 16 or not 1 <= token <= 0xFFFFFFFF or
                len({d.name for d in self.descriptors}) != len(self.descriptors) or queue_size < 1):
            raise ValueError("记录需要唯一选定变量、有效 token 和正队列容量")
        if os.path.exists(self.path) or os.path.exists(self.metadata_path):
            raise FileExistsError("记录文件或元数据已存在，请换新文件名")
        self.token = token
        self._queue = queue.Queue(maxsize=queue_size)
        self._lock = threading.Lock()
        self._finish = threading.Event()
        self._accepting = True
        self._clock = debug.SampleClock()
        self._stats = dict(status="recording", observed_samples=0, accepted_samples=0,
                           written_samples=0, accepted_events=0, written_events=0,
                           not_recorded=0, queue_high_water=0, decode_errors=0, error=None)
        self._metadata = dict(format_version=1, project=project, source="selected_variable_stream",
                              requested_hz=hz, token=token, start_utc_ns=time.time_ns(),
                              variables=[asdict(d) for d in self.descriptors],
                              context=metadata or {},
                              boundary="CRC-valid received frames; not a serial byte capture; no gap interpolation")
        self._csv = self._meta = None
        try:
            self._csv = open(self.path, "x", encoding="utf-8-sig", newline="")
            self._meta = open(self.metadata_path, "x", encoding="utf-8")
            self._writer = csv.writer(self._csv)
            self._writer.writerow(["record_kind", "received_utc_ns", "sequence", "token", "status",
                                   "device_timestamp_us", "device_elapsed_s", "missing_before",
                                   "duplicate", "clock_rejected", "valid_mask", "payload_hex", "event_json"] +
                                  [field for d in self.descriptors for field in (d.name, d.name+".valid")])
            self._write_metadata()
            self._csv.flush()
        except Exception:
            if self._csv is not None: self._csv.close()
            if self._meta is not None: self._meta.close()
            raise
        self._thread = threading.Thread(target=self._run, name="telemetry-csv", daemon=True)
        self._thread.start()

    def fail(self, message):
        """接收投递或写盘失败：保留已接受的数据，明确结束为不完整。"""
        with self._lock:
            self._stats["error"] = self._stats["error"] or str(message)
            self._accepting = False
        self._finish.set()

    def offer_frame(self, frame, received_ns):
        sample = frame.msg_id == debug.SAMPLE_ID and frame.length and frame.op_id == self.token
        event = frame.msg_id == response_id(debug.WRITE)
        if not (sample or event):
            return
        with self._lock:
            if sample: self._stats["observed_samples"] += 1
            if not self._accepting:
                self._stats["not_recorded"] += 1
                return
            try:
                self._queue.put_nowait(("sample" if sample else "write_ack", frame, received_ns))
            except queue.Full:
                self._stats["not_recorded"] += 1
                self._stats["error"] = "CSV 写入队列已满，记录不完整；未覆盖旧记录"
                self._accepting = False
                self._finish.set()
                return
            key = "accepted_samples" if sample else "accepted_events"
            self._stats[key] += 1
            self._stats["queue_high_water"] = max(self._stats["queue_high_water"], self._queue.qsize())

    def snapshot(self):
        with self._lock:
            return dict(self._stats, path=self.path, metadata_path=self.metadata_path,
                        accepting=self._accepting, pending=self._queue.qsize())

    def close(self, reason="user_stop", connection_end=None, timeout=10):
        with self._lock:
            self._accepting = False
            self._metadata["stop_reason"] = reason
            if connection_end is not None: self._metadata["connection_end"] = connection_end
        self._finish.set()
        self._thread.join(timeout)
        if self._thread.is_alive():
            self.fail("CSV 写盘未及时结束，不能确认文件完整")
            raise TimeoutError(self.snapshot()["error"])
        return self.snapshot()

    def _write_metadata(self):
        data = dict(self._metadata, statistics=self.snapshot())
        self._meta.seek(0)
        json.dump(data, self._meta, ensure_ascii=False, indent=2, allow_nan=False)
        self._meta.truncate()
        self._meta.flush()

    def _row(self, kind, frame, received_ns):
        row = [kind, received_ns, frame.seq, frame.op_id, frame.status] + [""]*8
        row[11] = frame.payload.hex()
        fields = [""]*(2*len(self.descriptors))
        if kind == "write_ack":
            event = dict(meaning="device write response; not the exact control application time")
            if len(frame.payload) == 8:
                variable_id, value_type, valid, bits = struct.unpack("<HBBI", frame.payload)
                event.update(id=variable_id, type=value_type, valid=valid, value_bits=bits)
            row[12] = json.dumps(event, separators=(",", ":"))
            return row+fields
        try:
            timestamp, _, valid = debug.decode_sample(frame.payload, self.descriptors)
            previous_missing = self._clock.missing
            previous_duplicates = self._clock.duplicates
            stamp = self._clock.push(frame.seq, timestamp)
            row[5:11] = [timestamp, "" if stamp is None else stamp[0],
                         self._clock.missing-previous_missing,
                         int(self._clock.duplicates != previous_duplicates),
                         int(stamp is None and self._clock.duplicates == previous_duplicates),
                         struct.unpack_from("<H", frame.payload, 4)[0]]
            raw_values = struct.unpack_from("<%dI" % len(self.descriptors), frame.payload, 8)
            for i, (descriptor, bits, ok) in enumerate(zip(self.descriptors, raw_values, valid)):
                fields[2*i] = debug.decode_bits(descriptor.kind, bits)
                fields[2*i+1] = int(ok)
        except (ValueError, struct.error) as exc:
            row[12] = json.dumps(dict(decode_error=str(exc)), ensure_ascii=False)
            with self._lock: self._stats["decode_errors"] += 1
        return row+fields

    def _run(self):
        flushed = time.monotonic()
        try:
            while True:
                try:
                    kind, frame, received_ns = self._queue.get(timeout=0.1)
                except queue.Empty:
                    if self._finish.is_set(): break
                else:
                    self._writer.writerow(self._row(kind, frame, received_ns))
                    with self._lock:
                        self._stats["written_samples" if kind == "sample" else "written_events"] += 1
                if time.monotonic()-flushed >= 1:
                    self._csv.flush()
                    os.fsync(self._csv.fileno())
                    flushed = time.monotonic()
            self._csv.flush()
            os.fsync(self._csv.fileno())
        except Exception as exc:
            self.fail("CSV 写入失败："+str(exc))
        finally:
            with self._lock:
                self._accepting = False
                self._stats.update(telemetry_missing=self._clock.missing, duplicates=self._clock.duplicates,
                                   clock_rejected=self._clock.segments,
                                   status="failed" if self._stats["error"] else "closed")
                self._metadata["end_utc_ns"] = time.time_ns()
            try:
                self._write_metadata()
            except Exception as exc:
                self.fail("CSV 元数据保存失败："+str(exc))
                with self._lock: self._stats["status"] = "failed"
            finally:
                self._csv.close()
                self._meta.close()
