"""Import first. Keeps each process to one thread, so two processes stay on two cores."""
import os

for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "IGL_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "1")
