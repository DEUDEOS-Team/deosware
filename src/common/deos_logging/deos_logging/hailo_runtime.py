from __future__ import annotations

"""
Paylaşımlı Hailo-8 VDevice Çalışma Zamanı Yöneticisi (HailoSharedRuntime).

Sorun:
  İki ayrı model (`detection.hef` ve `lane_seg.hef`) varsayılan `VDevice()` ile açıldığında
  ikinci model `/dev/hailo0` üzerinde `HAILO_OUT_OF_PHYSICAL_DEVICES` hatası alır.

Çözüm:
  1) Aynı süreç içinde birden fazla ROS 2 düğümü çalıştırıldığında (`MultiThreadedExecutor`),
     tek bir `VDevice` örneğini `HailoSchedulingAlgorithm.ROUND_ROBIN` ile paylaşır.
  2) Ayrı süreçlerde çalıştırıldığında `multi_process_service=True` + ortak `group_id` dener;
     host üzerinde `hailort_service` yoksa otomatik olarak yerel `VDevice`'a düşer.
"""

from contextlib import ExitStack
import threading
from typing import Optional


class HailoModelSession:
    """Kalıcı UINT8 giriş / FLOAT32 çıkış VStream oturumu."""

    def __init__(
        self,
        hef_path: str,
        use_scheduler: bool = True,
        group_id: str = "DEOS_HAILO_SHARED",
    ) -> None:
        from hailo_platform import (  # type: ignore
            ConfigureParams,
            FormatType,
            HEF,
            HailoStreamInterface,
            InferVStreams,
            InputVStreamParams,
            OutputVStreamParams,
        )

        self._stack = ExitStack()
        self._infer_lock = threading.Lock()
        self.hef = HEF(str(hef_path))

        vdevice, scheduler_active = _SharedVDeviceHolder.acquire(
            use_scheduler=use_scheduler, group_id=group_id
        )
        self._uses_shared_vdevice = True

        cfg = ConfigureParams.create_from_hef(hef=self.hef, interface=HailoStreamInterface.PCIe)
        self.net_group = vdevice.configure(self.hef, cfg)[0]

        in_params = InputVStreamParams.make(self.net_group, format_type=FormatType.UINT8)
        out_params = OutputVStreamParams.make(self.net_group, format_type=FormatType.FLOAT32)

        in_info = self.hef.get_input_vstream_infos()[0]
        out_infos = self.hef.get_output_vstream_infos()

        self.input_name: str = in_info.name
        shape = tuple(in_info.shape)
        if len(shape) == 4:
            self.input_h = int(shape[1])
            self.input_w = int(shape[2])
        else:
            self.input_h = 640
            self.input_w = 640

        self.output_names: list[str] = [o.name for o in out_infos]
        self.output_shapes: dict[str, tuple] = {o.name: tuple(o.shape) for o in out_infos}

        # HailoRT kuralı: ROUND_ROBIN scheduler aktifken manuel activate() çağrılmaz;
        # scheduler kapalıysa (NONE) net_group.activate() zorunludur.
        if not scheduler_active:
            net_params = self.net_group.create_params()
            self._stack.enter_context(self.net_group.activate(net_params))

        self._pipeline = self._stack.enter_context(
            InferVStreams(self.net_group, in_params, out_params)
        )

    def infer(self, uint8_nhwc_batch) -> dict:
        with self._infer_lock:
            return self._pipeline.infer({self.input_name: uint8_nhwc_batch})

    def close(self) -> None:
        try:
            self._stack.close()
        finally:
            if getattr(self, "_uses_shared_vdevice", False):
                self._uses_shared_vdevice = False
                _SharedVDeviceHolder.release()


class _SharedVDeviceHolder:
    _lock = threading.Lock()
    _vdevice = None
    _ref_count = 0
    _scheduler_active = False

    @classmethod
    def acquire(cls, use_scheduler: bool, group_id: str):
        from hailo_platform import HailoSchedulingAlgorithm, VDevice  # type: ignore

        with cls._lock:
            if cls._vdevice is not None:
                cls._ref_count += 1
                return cls._vdevice, cls._scheduler_active

            if use_scheduler:
                # 1. Ayrı süreçler arası paylaşım için multi_process_service dene
                try:
                    params = VDevice.create_params()
                    params.scheduling_algorithm = HailoSchedulingAlgorithm.ROUND_ROBIN
                    params.group_id = group_id
                    params.multi_process_service = True
                    cls._vdevice = VDevice(params)
                    cls._scheduler_active = True
                    cls._ref_count = 1
                    return cls._vdevice, True
                except Exception:
                    pass

                # 2. Aynı süreç içi çoklu model için ROUND_ROBIN (hailort_service gerektirmez)
                try:
                    params = VDevice.create_params()
                    params.scheduling_algorithm = HailoSchedulingAlgorithm.ROUND_ROBIN
                    params.group_id = group_id
                    cls._vdevice = VDevice(params)
                    cls._scheduler_active = True
                    cls._ref_count = 1
                    return cls._vdevice, True
                except Exception:
                    pass

            # 3. Tekil model fallback
            cls._vdevice = VDevice()
            cls._scheduler_active = False
            cls._ref_count = 1
            return cls._vdevice, False

    @classmethod
    def release(cls) -> None:
        with cls._lock:
            if cls._ref_count > 0:
                cls._ref_count -= 1
            if cls._ref_count == 0 and cls._vdevice is not None:
                try:
                    cls._vdevice.release()
                except Exception:
                    pass
                cls._vdevice = None
                cls._scheduler_active = False
