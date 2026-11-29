"""aero_id: tailsitter model identification from the live blackbox stream (see README.md)."""

import os

# One BLAS thread: the matrices are small, extra threads only spin, and on the companion they would
# take cores from bbstream_cli (UART reader). Must be set before numpy is imported.
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
