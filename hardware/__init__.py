"""Project A.R.C. Hardware Package."""

import os as _os
import sys as _sys

# Windows: print ₹, °, Ø and ± even when the console or a log file uses an old code page. (Files are always read
# and written as UTF-8 explicitly; this only covers printing.) Linux and macOS consoles are UTF-8 already.
if _os.name == "nt":
    for _stream in (_sys.stdout, _sys.stderr):
        if hasattr(_stream, "reconfigure") and (_stream.encoding or "").lower().replace("-", "") != "utf8":
            try:
                _stream.reconfigure(encoding="utf-8", errors="replace")
            except (OSError, ValueError):
                pass
