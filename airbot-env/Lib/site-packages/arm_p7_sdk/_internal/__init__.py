"""
Internal implementation details for arm_p7_sdk.

This package is NOT part of the public API.
Do not import from here unless you know what you are doing.
"""

__all__: list[str] = []


def __getattr__(name: str):
    raise AttributeError(
        "arm_p7_sdk._internal is an internal package and should not be imported."
    )
