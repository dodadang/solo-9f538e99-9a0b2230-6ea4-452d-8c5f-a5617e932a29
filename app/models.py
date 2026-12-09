"""Pydantic models for the ADC sample-run API."""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, Field


class SampleRunRequest(BaseModel):
    """Parameters for the in-repo two-channel sample.

    The default scenario (``scenario="sample"``) is the canonical in-repository
    traffic: each channel (ch0 = voltage, ch1 = current) requests two samples
    back to back.  The optional ``scenario="skew_stall"`` adds the skewed
    reader-stall corner: the voltage channel bursts four requests at the
    timing origin, the reader stays not-ready for ``skew_stall`` cycles and
    then remains ready, and the current channel issues one request at origin
    cycle +22; with adc_delay = 4 all five readings must be delivered within
    origin +75 cycles.

    Old request bodies (only adc_delay / reader_stall) keep working unchanged
    and default to the canonical sample scenario.
    """

    adc_delay: int = Field(
        default=4, ge=0, le=200,
        description="ADC 回报延时（时钟拍）。ADC 模型从收到启动 strobe 到返回 "
                    "adc_valid 的延迟参数；越大转换越慢。实际 start→done 拍数见 "
                    "conversions[].latency_cycles。",
        json_schema_extra={"examples": [0, 4, 20, 50]},
    )
    reader_stall: int = Field(
        default=2, ge=0, le=200,
        description="读端停顿（时钟拍，仅 sample 场景使用）。每次有效读数就绪后，"
                    "读端等待该拍数再拉高 rd_ready 完成握手；模拟读端反压。"
                    "0 表示就绪后下一拍即握手。",
        json_schema_extra={"examples": [0, 2, 10, 50]},
    )
    scenario: Literal["sample", "skew_stall"] = Field(
        default="sample",
        description="仿真场景：sample=随仓样例（两路各两笔，兼容旧请求/响应）；"
                    "skew_stall=可选偏斜停收场景（电压路连提 4 笔，读端停收 "
                    "skew_stall 拍后持续就绪，电流路在起点后第 22 拍提 1 笔）。",
    )
    skew_stall: int = Field(
        default=36, ge=0, le=200,
        description="偏斜停收场景（skew_stall）专用：以电压路首笔请求为起点，"
                    "读端保持未就绪的拍数，之后持续就绪。默认 36。",
        json_schema_extra={"examples": [0, 20, 36, 50]},
    )


class HealthResponse(BaseModel):
    status: str
    iverilog: str
    vvp: str
    repo_root: str
    sample_files: list[str]
