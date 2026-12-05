import sys
import os
import logging
from pathlib import Path
from loguru import logger as _logger

LOG_DIR = Path("logs")
LOG_DIR.mkdir(exist_ok=True)

LOG_FILE = LOG_DIR / "app.log"

LEVEL_COLORS = {
    "DEBUG": "cyan",
    "INFO": "white",
    "WARNING": "yellow",
    "ERROR": "red",
    "CRITICAL": "bold red",
}


class LoggerWrapper:
    def __init__(self, logger):
        self._logger = logger

    def info(self, *args, **kwargs):
        self._logger.opt(depth=1).info(self._join(args), **kwargs)

    def debug(self, *args, **kwargs):
        self._logger.opt(depth=1).debug(self._join(args), **kwargs)

    def warning(self, *args, **kwargs):
        self._logger.opt(depth=1).warning(self._join(args), **kwargs)

    def error(self, *args, **kwargs):
        self._logger.opt(depth=1).error(self._join(args), **kwargs)

    def exception(self, *args, **kwargs):
        self._logger.opt(depth=1).exception(self._join(args), **kwargs)

    @staticmethod
    def _join(args):
        return " ".join(str(a) for a in args)


class InterceptHandler(logging.Handler):
    """Redirect standard logging to loguru"""

    def emit(self, record: logging.LogRecord):
        try:
            level = _logger.level(record.levelname).name
        except ValueError:
            level = record.levelno

        frame, depth = logging.currentframe(), 2
        while frame and frame.f_code.co_filename == logging.__file__:
            frame = frame.f_back
            depth += 1

        _logger.opt(
            depth=depth,
            exception=record.exc_info,
        ).log(level, record.getMessage())


def _format_debug(record):
    level_name = record["level"].name
    color = LEVEL_COLORS.get(level_name, "white")

    extra = " ".join(f"{k}={v}" for k, v in record["extra"].items())
    if extra:
        extra = f"<cyan>{extra}</cyan> | "

    return (
        "<green>{time:YYYY-MM-DD HH:mm:ss.SSS}</green> | "
        f"<{color}>{{level:<8}}</{color}> | "
        f"<{color}>{{function:<20}}</{color}> | "
        f"{extra}<{color}>{{message}}</{color}>\n"
        "{exception}"
    )


def _format_normal(record):
    level_name = record["level"].name
    color = LEVEL_COLORS.get(level_name, "white")

    extra = " ".join(f"{k}={v}" for k, v in record["extra"].items())
    if extra:
        extra = f"<cyan>{extra}</cyan> | "

    return (
        "<green>{time:YYYY-MM-DD HH:mm:ss.SSS}</green> | "
        f"<{color}>{{level:<8}}</{color}> | "
        f"{extra}<{color}>{{message}}</{color}>\n"
        "{exception}"
    )


def _setup_logger():
    _logger.remove()

    env_level = os.getenv("AIRBOT_ARM_SDK_DEBUG", "").lower()
    is_debug = env_level == "on"

    console_level = "DEBUG" if is_debug else "INFO"
    console_format = _format_debug if is_debug else _format_normal

    _logger.add(
        sys.stdout,
        level=console_level,
        format=console_format,
        colorize=True,
        enqueue=True,
        backtrace=True,
        diagnose=False,
    )

    _logger.add(
        LOG_FILE,
        level="DEBUG",
        format=_format_debug,
        colorize=False,
        rotation="10 MB",
        retention="14 days",
        compression="zip",
        enqueue=True,
        backtrace=True,
        diagnose=False,
    )

    logging.basicConfig(handlers=[InterceptHandler()], level=0, force=True)

    return _logger


_raw_logger = _setup_logger()
logger = LoggerWrapper(_raw_logger)

if __name__ == "__main__":
    logger.info("logger self-test start")

    logger.debug("debug message")
    logger.info("info message")
    logger.warning("warning message")
    logger.error("error message")

    try:
        raise Exception("test")
    except Exception:
        logger.exception("exception test")

    a = "1"
    b = "2"
    c = 3
    logger.info(a, b, c)

    logger.info("logger self-test finished")
