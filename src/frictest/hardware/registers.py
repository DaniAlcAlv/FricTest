"""Treadmill-driver register map.

Source: AllenNeuralDynamics/harp.device.treadmill-driver, firmware/docs/register_map.csv
"""
from harp.protocol import RegisterBase
from harp.protocol._payload import PayloadU8, PayloadU16, PayloadU32
from harp.protocol._payload_type import PayloadType


class TorqueSensorRaw(RegisterBase):
    address = 0x32
    payload_type = PayloadType.U16
    payload_class = PayloadU16


class TorqueLoadCurrentRaw(RegisterBase):
    address = 0x33
    payload_type = PayloadType.U16
    payload_class = PayloadU16


class EncoderMeasRaw(RegisterBase):
    address = 0x34
    payload_type = PayloadType.U32
    payload_class = PayloadU32


class TorqueLoadSetpointRaw(RegisterBase):
    address = 0x35
    payload_type = PayloadType.U32
    payload_class = PayloadU32


class SubsystemReset(RegisterBase):
    """bit 0 resets the encoder count, bit 1 the torque-load PI loop."""
    address = 0x36
    payload_type = PayloadType.U8
    payload_class = PayloadU8
