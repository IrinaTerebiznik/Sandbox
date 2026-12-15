# CV — Irina Terebiznik

- `Irina_Terebiznik_CV_EN.pdf` / `Irina_Terebiznik_CV_ES.pdf`: ready to send.
- `Irina_Terebiznik_CV.yaml` (English) and `Irina_Terebiznik_CV_es.yaml` (Spanish): the source. Keep both in sync.

## Regenerate the PDFs

Uses [RenderCV](https://github.com/rendercv/rendercv) v2.8:

```bash
python3 -m venv .venv && .venv/bin/pip install "rendercv[full]==2.8"
.venv/bin/rendercv render Irina_Terebiznik_CV.yaml
.venv/bin/rendercv render Irina_Terebiznik_CV_es.yaml
```

The PDFs land in `rendercv_output/`.
