### December 7, 2026 — Streamlit Dark Mode & Charting
* **Tool:** ChatGPT
* **What I asked for:** Add dark mode styling and Altair charts to `sim.py`.
* **What I kept:** The Altair charting integration (`83a1285`).
* **What I rejected/changed:** Removed all custom dark mode CSS/styling code (`aa16818`) after learning Streamlit natively supports dark mode via built-in theming (`theme="streamlit"`). Custom CSS added unnecessary complexity and risked breaking across Streamlit versions.
