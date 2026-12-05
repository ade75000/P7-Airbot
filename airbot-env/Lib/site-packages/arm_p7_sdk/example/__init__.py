"""
Example scripts for arm_p7_sdk.

These are NOT part of the public API.
Use via CLI, not via import.
"""

__all__: list[str] = []


def __getattr__(name: str):
    raise AttributeError(
        "arm_p7_sdk._examples is for example scripts only, not a public API."
    )
