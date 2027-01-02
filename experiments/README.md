# BRAAVOS Experiments Index

This directory separates **active reusable verification helpers** from **historical pre-v0.2 design studies**.

| Directory / File | Status | Purpose & Reproduction |
|---|---|---|
| [`verif_factory/`](verif_factory/README.md) | **Active** (keep) | Reusable protocol wire checkers (`verif_factory/checkers/`), RTL mutation/fuzzing utilities imported by active `v02/verif/` test suites. |
| [`arch_lab/`](arch_lab/batch2/RESULTS.md) | **Historical archive** | Completed Stage 0 six-candidate architecture bake-off (`batch1/`, `batch2/`). Re-run Batch 2: `python3 experiments/arch_lab/batch2/run_batch2.py`. |
| [`pain_test/`](pain_test/RESULTS.md) | **Historical archive** | Completed v0.1 bit-engine simulation stress-test audit motivating v0.2 VLIW RTL. Re-run: `make -C experiments/pain_test` (see `pain_test/RESULTS.md`). |
| `build_brief_pdf.py` | **Retired** (removed) | Obsolete v0.2 exploration brief PDF generator removed during Phase 3 cleanup (`B3`); recoverable from Git history. |
