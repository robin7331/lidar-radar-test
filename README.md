# Radar GUI

A Python application to visualize Lidar data from a Dreame vacuum robot sensor. The application displays a radar-like interface with a rotating scan, distance rings, and a zoom control.

Note: This is entirely vibe-coded 🚀

## Prerequisites

- [uv](https://github.com/astral-sh/uv) (An extremely fast Python package installer and resolver)
- A Lidar sensor connected via a serial port (UART 115200 8N1)

## Installation & Running

This project uses `uv` for dependency management and execution.

1.  **Create a virtual environment:**

    ```bash
    uv venv
    ```

2.  **Install dependencies:**

    ```bash
    uv pip install -r requirements.txt
    ```

3.  **Run the application:**

    ```bash
    uv run main.py
    ```

## Usage

1.  Launch the application.
2.  Select the correct serial port from the dropdown menu.
3.  Click **Connect**.
4.  Use the **Zoom** slider to adjust the range of the radar view (1m to 12m).
