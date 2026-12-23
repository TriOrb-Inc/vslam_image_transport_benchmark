"""配信開始時に検証し、実験結果と一緒に保存する設定。"""

from __future__ import annotations

import re
from typing import Literal

from pydantic import BaseModel, Field, StrictStr, conint, validator


TOPIC_NAME = re.compile(r"/[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*\Z")


class SettingsModel(BaseModel):
    class Config:
        extra = "forbid"
        allow_inf_nan = False

    @validator("*", pre=True)
    def reject_boolean_numbers(cls, value, field):
        """JSONのtrue/falseを数値設定へ暗黙変換しない。"""
        if isinstance(value, bool) and field.type_ is not bool:
            raise ValueError("数値設定にtrue/falseは指定できません。")
        return value


class TopicMapping(SettingsModel):
    source: StrictStr
    target: StrictStr


class DelaySettings(SettingsModel):
    delay_ms: float = Field(default=100, ge=0, le=5000)
    jitter_ms: float = Field(default=0, ge=0, le=1000)
    jitter_mode: Literal["independent", "common"] = "independent"
    seed: conint(strict=True, ge=0, le=2147483647) = 1
    per_topic_delay_ms: dict[StrictStr, float] = Field(default_factory=dict)
    queue_size: conint(strict=True, ge=1, le=10000) = 200
    max_buffer_mb: conint(strict=True, ge=16, le=4096) = 256
    dispatch_mode: Literal["timer", "immediate"] = "timer"

    @validator("dispatch_mode")
    def check_immediate(cls, value, values):
        if value == "immediate" and (
            values.get("delay_ms") or values.get("jitter_ms")
            or any(values.get("per_topic_delay_ms", {}).values())
        ):
            raise ValueError("即時中継では遅延、揺らぎ、カメラ別の追加遅延をすべて0にしてください。")
        return value

    @validator("per_topic_delay_ms", pre=True)
    def validate_extra_delays(cls, value):
        """追加遅延を有限の非負msに限定する。topicの所属はAPIで確認する。"""
        if not isinstance(value, dict) or len(value) > 64:
            raise ValueError("カメラ別の追加遅延は64件までのtopicと値で指定してください。")
        for topic, delay in value.items():
            if not isinstance(topic, str) or not TOPIC_NAME.fullmatch(topic):
                raise ValueError("追加遅延のキーは有効な絶対topic名にしてください。")
            if isinstance(delay, bool) or not isinstance(delay, (int, float)) or not 0 <= delay <= 5000:
                raise ValueError("カメラ別の追加遅延は0〜5000 msの有限値にしてください。")
        return value


class H264Settings(SettingsModel):
    quality_mode: Literal["crf", "qp", "bitrate"] = "crf"
    crf: float = Field(default=23, ge=0, le=51)
    qp: conint(strict=True, ge=0, le=51) = 23
    bitrate_kbps: conint(strict=True, ge=64, le=100000) = 8000
    gop_size: conint(strict=True, ge=1, le=300) = 20
    keyframe_mode: Literal["aligned", "staggered"] = "aligned"
    preset: Literal[
        "ultrafast", "superfast", "veryfast", "faster", "fast", "medium", "slow", "slower", "veryslow"
    ] = "veryfast"
    decoder: Literal["local", "external"] = "local"
    bandwidth_kbps: conint(strict=True, ge=0, le=1_000_000) = 0
    max_buffer_mb: conint(strict=True, ge=16, le=4096) = 256

    queue_policy: Literal["fifo", "deadline", "latest"] = "fifo"
    max_wait_ms: conint(strict=True, ge=1, le=30_000) = 200
    sync_cameras: bool = True

    @validator("queue_policy")
    def check_bandwidth(cls, value, values):
        if value != "fifo" and not values.get("bandwidth_kbps"):
            raise ValueError("画像の選別には送信帯域の上限を指定してください。")
        return value

    @validator("sync_cameras", pre=True)
    def check_sync(cls, value):
        if not isinstance(value, bool):
            raise ValueError("カメラ同期はtrue/falseで指定してください。")
        return value


class InitialPoseSettings(SettingsModel):
    mode: Literal["off", "once", "repeat", "advance"] = "off"
    timeout_sec: float = Field(default=90, ge=0.001)


class DdsSettings(SettingsModel):
    # None keeps the process's existing RMW / XML settings, including non-Fast DDS.
    player_shm_kib: conint(strict=True, ge=512, le=131072) | None = None
    output_shm_kib: conint(strict=True, ge=512, le=131072) | None = None
    statistics: bool = False

    @validator("statistics", pre=True)
    def check_statistics(cls, value):
        if not isinstance(value, bool):
            raise ValueError("DDS統計はtrue/falseで指定してください。")
        return value

    def resolve(self, mode: str) -> dict:
        if mode == "raw" and self.output_shm_kib is not None:
            raise ValueError("raw配信では再生側のSHM容量を指定してください。")
        return self.dict()


class TimingSettings(SettingsModel):
    enabled: bool = False
    save_poses: bool = False
    topic: StrictStr = "/public_pose"
    message_type: Literal["auto", "pose", "pose_covariance", "odometry", "transform"] = "pose"
    reference_source: StrictStr = ""
    period_ms: conint(strict=True, ge=1, le=1000) = 50
    threshold_ms: conint(strict=True, ge=1, le=60000) = 200
    tail_ms: conint(strict=True, ge=0, le=30000) = 2000

    def resolve(self, mappings, mode: str, wait_for_pose: bool = False) -> dict:
        result = self.dict()
        if self.enabled or self.save_poses or wait_for_pose:
            sources = {item["source"] for item in mappings}
            targets = {item["target"] for item in mappings}
            if mode == "h264":
                targets.update(item["target"] + "/ffmpeg" for item in mappings)
            if not TOPIC_NAME.fullmatch(self.topic) or self.topic in targets | {"/clock", "/rosout", "/parameter_events"}:
                raise ValueError("姿勢の配信先には画像やROS標準topicと異なる有効な絶対topic名を指定してください。")
            if self.reference_source and self.reference_source not in sources:
                raise ValueError("基準カメラは配信する画像topicから選択してください。")
            result["reference_source"] = self.reference_source or mappings[0]["source"]
        return result


class PlayRequest(SettingsModel):
    bag_id: StrictStr
    mappings: list[TopicMapping] = Field(min_items=1, max_items=64)
    rate: float = Field(default=1.0, ge=0.1, le=4.0)
    initial_pose: InitialPoseSettings = Field(default_factory=InitialPoseSettings)
    publish_clock: bool = False
    mode: Literal["raw", "delay", "h264"] = "raw"
    delay: DelaySettings = Field(default_factory=DelaySettings)
    h264: H264Settings = Field(default_factory=H264Settings)
    dds: DdsSettings = Field(default_factory=DdsSettings)
    timing: TimingSettings = Field(default_factory=TimingSettings)

    def experiment(self) -> dict:
        """省略値も埋めた実験条件を返し、再実行と結果比較を可能にする。"""
        return {"mode": self.mode, "delay": self.delay.dict(), "h264": self.h264.dict(),
                "dds": self.dds.resolve(self.mode),
                "initial_pose": self.initial_pose.dict(),
                "timing": self.timing.resolve([m.dict() for m in self.mappings], self.mode,
                                              self.initial_pose.mode != "off")}
