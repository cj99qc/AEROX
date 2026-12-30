"""ROS 2 Humble adapter for AEROX's simulator-independent mission contract."""

from .wire import decode_envelope, encode_envelope

__all__ = ["decode_envelope", "encode_envelope"]
