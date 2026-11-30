# Bike + pedestrian network results

The MPC, actuated and fixed-time results for the network with bike lanes. They were copied
from branch `main-bike` (commit 168b2a6, 15 Jul 2026) with their folder layout unchanged.

The other folders in `Results/` are from the pedestrian-only network. That version of the
code is on branch `main-pedestrian-only`.

**Made before the last-link fix (28 Nov 2026).** The MPC used to drop the last signal link
(`signal_state[:-1]` in `agent/mpc_agent.py`, crossing c5). This changed its pedestrian
timings in three set-ups, so their `multi_scale` files are affected: `Exclusive/` (13 files),
`Concurrent-Permitted Right/` (45) and `Concurrent-LPI/` (49). The actuated files and the
delayed_turn and protected_right set-ups are not affected.

**Conflict counts.** The lines "number of conflicts between vehicles and cyclists" and "...between
vehicles and vehicles" in every file here counted each car–bike pair about twice and put most of the others in the car–car count (a precedence slip in `get_number_of_conflicts`, fixed on 30 Nov 2026). On the SSM files left in
`environment/simulation_data/`, car–bike counts were about twice the corrected ones and almost
every car–car conflict was a car–bike pair. The SSM files behind these results were
overwritten run by run, so the counts cannot be recomputed; the runs have to be repeated.
The right-turn vehicle–pedestrian conflicts are counted separately and are not affected.
