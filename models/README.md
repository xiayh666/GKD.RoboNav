# Region Denoiser D2

Frozen 6705-parameter region-membership denoiser, trained in the existing offline D2 experiment. It removes false occupied regions; it does not classify ground or certify traversability.

- `region-denoiser-v2.pt`: original trained tensors, SHA256 `e2eed92b265a75baa76896aedbec0e9567c40c078bcfc06c7b666e0f78838660`.
- `region-denoiser-v2.npz`: same numeric tensors exported for NumPy CPU inference, SHA256 `65ccee151f40cbf3707e12907fd6fa907ac6672bd51b21ebedb21830de5a0afc`.
- Threshold 0.2; native model feature resolution 0.1m.

`tools/export_region_model.py` exports the graph without training. Both hashes are checked by `tools/online_denoise.py`. Runtime needs NumPy/SciPy, not Torch/MKL; optional native feature packing has a NumPy fallback. Keep both files with the deployment. Tests compare actual frozen Torch inference and NumPy probabilities and threshold decisions; the recorded live scan maximum probability delta is 2.98e-7.

`tools/arena_source.py` enables model inference by default. `--no-denoise` retains raw native LIO/raster output. `--denoise-capture PATH` is an explicit debugging option that captures one valid public inference input; it is off by default. Do not treat removed/unknown cells as free space.

Arena integration and visual acceptance: `/home/xiayh/gkd/gkd_arena/.worktrees/main/doc/navigation-denoise/使用说明.md`.
