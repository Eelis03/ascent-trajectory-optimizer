"""Tier 1: what the installed package delivers to whoever installs it."""

from __future__ import annotations

from pathlib import Path

import ascent_optimizer

PACKAGE_DIR = Path(ascent_optimizer.__file__).resolve().parent


def test_the_package_ships_a_typing_marker() -> None:
    """PEP 561 marker, inside the package directory beside ``__init__.py``.

    This project is checked by mypy in strict mode, and without this file none
    of that reaches a caller: a type checker run against code that imports
    ``ascent_optimizer`` treats every symbol in it as untyped unless the marker
    is present in the installed package, not merely in the source tree.
    """
    marker = PACKAGE_DIR / "py.typed"
    assert marker.is_file(), f"no py.typed in {PACKAGE_DIR}"
    assert (PACKAGE_DIR / "__init__.py").is_file()
    assert marker.read_bytes() == b"", "the marker is a flag, and carries no content"


def test_the_package_exports_what_it_documents() -> None:
    """Every name in ``__all__`` is importable from the package root."""
    for name in ascent_optimizer.__all__:
        assert hasattr(ascent_optimizer, name), name
