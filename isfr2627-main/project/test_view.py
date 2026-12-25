"""The window with the real world, without a screen."""

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt

from project import view

LINES = "time,x,y,yaw,touching,where\n0.1,-7,-4,1.5,0,\n0.2,-6,-4,1.5,3,-6 -4 0.5\n"


def test_the_robot_shows_in_the_real_world(tmp_path, monkeypatch):
    """The referee once wrote a column more, and the robot was gone from the window."""
    monkeypatch.setattr(view, "RUNS", tmp_path)
    monkeypatch.setattr(view, "TRUTH", tmp_path / "truth.csv")
    (tmp_path / "truth.csv").write_text(LINES + "0.3,-5")  # half a line at the end
    world = view.Reality(plt.figure().add_subplot())
    world.update()
    assert "raakt iets aan" in world.drawn[-1].get_text()
