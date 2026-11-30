"""Command-line handling shared by the HAC scripts."""
import argparse
import os
import random

import numpy as np
import torch

import hrl  # noqa: F401  (sys.path setup)
from hac_config import load_config
from hrl.common.paths import HAC_DIR


def parser(description):
    p = argparse.ArgumentParser(description=description)
    p.add_argument("--config", help="JSON file with HACConfig overrides")
    p.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                   help="override one HACConfig field (repeatable), e.g. --set episodes=50")
    p.add_argument("--run-name", help="folder under 'agent - HAC/runs/' (default: config run_name)")
    return p


def seed_agents(seed):
    """Seed the agents' random numbers: Python's random, NumPy's global generator and torch.
    SUMO and the demand have their own seeds (hrl/runner.py), so this changes no traffic.
    The repo's route generator reseeds Python's random with the traffic seed every episode, so
    the HAC code draws its own random numbers from NumPy and torch only."""
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)


def setup(args):
    cfg = load_config(args.config, args.set)
    if args.run_name:
        cfg.run_name = args.run_name
    seed_agents(cfg.agent_seed)
    run_dir = os.path.join(HAC_DIR, "runs", cfg.run_name)
    os.makedirs(run_dir, exist_ok=True)
    return cfg, run_dir
