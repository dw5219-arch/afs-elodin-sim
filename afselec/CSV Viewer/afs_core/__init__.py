"""
afs_core: the AFS Flight Data Viewer's logic, without any user interface.

Both front ends use these modules unchanged:
  * the desktop app (flight_viewer.py, PySide6 / pyqtgraph)
  * the web viewer (web/, which runs these same files in the browser through Pyodide)

So anything that computes something (reading logs, time bases, flight events, derived signals,
statistics, spectra, the roll fit, the 3D track, export column groups ...) belongs here, and the
front ends only display it. Keep this package free of Qt and of any browser code: numpy, pandas
and (for the roll fit) scipy only.
"""
