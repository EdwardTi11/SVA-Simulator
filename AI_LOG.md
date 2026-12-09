### December 7, 2026 — Streamlit Dark Mode & Charting
* **Tool:** ChatGPT
* **What I asked for:** Add dark mode styling and Altair charts to `sim.py`.
* **What I kept:** The Altair charting integration (`83a1285`).
* **What I rejected/changed:** Removed all custom dark mode CSS/styling code (`aa16818`) after learning Streamlit natively supports dark mode via built-in theming (`theme="streamlit"`). Custom CSS added unnecessary complexity and risked breaking across Streamlit versions.

### December 8, 2026 — Pytest Code
* **Tool:** Gemini
* **What I asked for:** Writing unit tests to `math_model.py`.
* **What I kept:** Kept the unit test code as it is.
* **What I changed:** Changed the import path for `math_model.py` to be src.math_model and configured `pyproject.toml` to add `pythonpath = ["."]` so pytest can access `math_model.py`.