# HSLVision public RGB replay

These three selected images are copied from the HSLVision test export, revision
`7c0b480d8ecbc3ccb8bc2efc46db8dfd5a4fa67a`. The six-digit suffix identifies
the row in the exported test split. The original recording prefix is
`cologne-2026-field-a`. Credit: whIRLwind Amsterdam and the HSLVision authors.
The source dataset is [HSLVision](https://huggingface.co/datasets/whirlwind-ams/hslvision)
under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The fixture
contains only RGB images. The replay synthesizes frame spacing, depth, TF,
maps and movement.

Run from the repository root with the shell's Python environment set up for
Ultralytics and PyTorch:

```powershell
$frames = @(Get-ChildItem research/rescue_vision/fixtures/hslvision_replay -Filter *.jpg |
    Sort-Object Name | ForEach-Object { $_.FullName })
python lite2_sim/tools/verify_rescue_replay.py --images @frames --device 0 `
  --weights research/rescue_vision/weights/yolov8n_hslvision.pt `
  --out research/rescue_vision/results/public_rgb_closed_loop.json
```

Use `--device cpu` for CPU inference.
