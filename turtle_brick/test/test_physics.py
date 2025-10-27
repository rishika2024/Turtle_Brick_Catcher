import math
import pytest
import numpy as np
from turtle_brick.physics import World


@pytest.fixture
def world():
    """Create a default World instance for testing."""
    return World(
 
        dt=0.1,
        height=0.5,
        theta=0.0,
        base_coordinates=[1.0, 1.0],
    )


def test_init(world):
    """Test initialization of World attributes."""
    assert math.isclose(world.gravity, -9.81)
    assert world.radius == 2.0
    assert isinstance(world.brick, tuple)
    assert len(world.brick) == 3


def test_get_brick(world):
    """Test get_brick returns correct coordinates."""
    assert world.get_brick() == (1.0, 1.0, 2.0)


def test_set_brick(world):
    """Test set_brick updates the brick position."""
    new_loc = (2.0, 2.0, 2.0)
    world.set_brick(new_loc)
    assert world.brick == new_loc


def test_drop(world):
    """Test drop method updates brick z position."""
    x, y, z_before = world.brick
    world.drop()
    x2, y2, z_after = world.brick

    # should increase downward acceleration (z decreases)
    assert z_after < z_before
    assert math.isclose(world.vel_z, world.gravity * world.dt, rel_tol=1e-6)

def test_drop_n_slide_tilting(monkeypatch):
    """Test sliding motion when theta > 0.1."""
    w = World(
        brick=(0.0, 0.0, 1.0),
        gravity=9.81,
        radius=1.0,
        dt=0.1,
        height=0.5,
        theta=0.3,
        base_coordinates=[0.0, 0.0],
    )
    monkeypatch.setattr(np, "sin", lambda x: math.sin(x))
    monkeypatch.setattr(np, "cos", lambda x: math.cos(x))
    w.drop_n_slide()
    assert isinstance(w.brick, tuple)
    assert len(w.brick) == 3


def test_drop_n_slide_after_landing(monkeypatch):
    """Test that brick sticks to platform after landing."""
    w = World(
        brick=(0.0, 0.0, 0.6),
        gravity=-9.81,
        radius=1.0,
        dt=0.1,
        height=0.5,
        theta=0.0,
        base_coordinates=[0.5, 0.5],
    )
    monkeypatch.setattr(np, "sin", lambda x: math.sin(x))
    monkeypatch.setattr(np, "cos", lambda x: math.cos(x))
    w.drop_n_slide()
    # Brick should follow base_coordinates
    assert math.isclose(w.brick[0], 0.5, rel_tol=1e-6)
    assert math.isclose(w.brick[1], 0.5, rel_tol=1e-6)
    assert w.brick[2] > w.height


