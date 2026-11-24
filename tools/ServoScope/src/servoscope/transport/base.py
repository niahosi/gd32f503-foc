from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Callable

RxCallback = Callable[[bytes], None]
ErrorCallback = Callable[[str], None]


class BaseTransport(ABC):
    """Abstract byte-stream transport (Serial, Mock, CAN-FD, J-Link RTT, TCP/UDP)."""

    def __init__(self) -> None:
        self._rx_callback: RxCallback | None = None
        self._error_callback: ErrorCallback | None = None

    def set_callbacks(
        self,
        on_rx: RxCallback | None = None,
        on_error: ErrorCallback | None = None,
    ) -> None:
        self._rx_callback = on_rx
        self._error_callback = on_error

    @property
    @abstractmethod
    def is_connected(self) -> bool:
        ...

    @abstractmethod
    def connect(self) -> None:
        ...

    @abstractmethod
    def disconnect(self) -> None:
        ...

    @abstractmethod
    def send(self, data: bytes) -> None:
        ...
