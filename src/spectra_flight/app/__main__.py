"""Entry point of `spectra-flight-app [LOG]`."""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence

from PySide6.QtCore import QCoreApplication, QThreadPool
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import QApplication, QMessageBox

from spectra_flight.app import icons, theme
from spectra_flight.app.spectra_loader import SpectraNotFound, load_spectra

EXIT_SPECTRA_MISSING = 3


def main(argv: Sequence[str] | None = None) -> int:
    args = argparse.ArgumentParser(prog="spectra-flight-app", description="PX4 flight log viewer")
    args.add_argument("log", nargs="?", help="a .ulg file to open")
    options = args.parse_args(None if argv is None else list(argv))

    app = QApplication.instance() or QApplication(sys.argv[:1])
    QCoreApplication.setOrganizationName("spectra-flight")
    QCoreApplication.setApplicationName("spectra-flight")
    theme.apply_theme(app)
    app.setWindowIcon(QIcon(icons.brand_pixmap(64)))
    try:
        load_spectra()
    except SpectraNotFound as exc:
        QMessageBox.critical(None, "Spectra not found", str(exc))
        return EXIT_SPECTRA_MISSING

    from spectra_flight.app.main_window import MainWindow

    window = MainWindow()
    window.show()
    if options.log:
        window.open_log(options.log)
    code = app.exec()
    QThreadPool.globalInstance().waitForDone(5000)  # no pool thread may outlive the window
    return code


if __name__ == "__main__":
    sys.exit(main())
