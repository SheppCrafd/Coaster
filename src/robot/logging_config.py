"""Shared console and file logging for Coaster command-line tools."""

from __future__ import annotations

import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_LOG = ROOT / "runs" / "logs" / "coaster.log"
FORMAT = "%(asctime)s | %(levelname)-8s | %(name)s | %(message)s"


def add_logging_arguments(parser) -> None:
    """Add the standard, consistent logging controls to an argparse parser."""
    parser.add_argument("--log-level", default="INFO",
                        choices=("DEBUG", "INFO", "WARNING", "ERROR"),
                        help="minimum severity written to the terminal and log file")
    parser.add_argument("--log-file", type=Path, default=DEFAULT_LOG,
                        help="log destination (default: runs/logs/coaster.log)")


def configure_logging(*, level: str = "INFO", log_file: Path | None = DEFAULT_LOG) -> logging.Logger:
    """Configure the robot logger once and return it.

    Both handlers have the same complete, timestamped record. The rotating file
    keeps five one-megabyte logs so a long unattended session cannot fill storage.
    """
    logger = logging.getLogger("robot")
    logger.setLevel(getattr(logging, level.upper()))
    logger.propagate = False

    for handler in list(logger.handlers):
        if getattr(handler, "_coaster_handler", False):
            logger.removeHandler(handler)
            handler.close()

    formatter = logging.Formatter(FORMAT)
    console = logging.StreamHandler()
    console._coaster_handler = True
    console.setFormatter(formatter)
    logger.addHandler(console)

    if log_file is not None:
        log_file.parent.mkdir(parents=True, exist_ok=True)
        file_handler = RotatingFileHandler(log_file, maxBytes=1_000_000, backupCount=5, encoding="utf-8")
        file_handler._coaster_handler = True
        file_handler.setFormatter(formatter)
        logger.addHandler(file_handler)
        logger.info("logging initialized | file=%s", log_file)
    return logger
