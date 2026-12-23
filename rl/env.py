"""Zing/Ming balancing and driving in Isaac Lab 3.0 (Newton, no Isaac Sim). The task maths is in mdp.py.

NOT RUN YET: written without Isaac Lab installed. Smoke-test on the training laptop before trusting it.

One policy for both robots: they differ by 45 g in the arm tips, less than the mass randomisation.
"""

import math, os
import numpy as np
import torch
import trimesh
import warp as wp
import isaaclab.sim as sim_utils
import isaaclab.terrains as tg
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.terrains import TerrainGeneratorCfg, TerrainImporterCfg
from isaaclab.utils import configclass
from isaaclab_newton.physics import MJWarpSolverCfg, NewtonCfg, NewtonCollisionPipelineCfg, NewtonShapeCfg
import mdp

MAX_DELAY = 4  # physics steps of 5 ms = 20 ms


def slab(difficulty, cfg):  # Newton rejects Isaac Lab's zero-thickness plane (found on Chhaya)
    sx, sy = cfg.size
    return [
        trimesh.creation.box((sx, sy, 0.5), trimesh.transformations.translation_matrix((sx / 2, sy / 2, -0.25)))
    ], np.array([sx / 2, sy / 2, 0.0])


@configclass
class SlabCfg(tg.SubTerrainBaseCfg):
    function = slab


FLAT = TerrainGeneratorCfg(
    size=(8.0, 8.0),
    border_width=20.0,
    num_rows=10,
    num_cols=10,
    use_cache=False,
    sub_terrains={"flat": SlabCfg(proportion=1.0)},
)
# Ranges are easiest -> hardest over 10 curriculum rows; the hardest row is the target in docs/plan.md
ROUGH = TerrainGeneratorCfg(
    size=(8.0, 8.0),
    border_width=20.0,
    num_rows=10,
    num_cols=20,
    use_cache=False,
    curriculum=True,
    sub_terrains={
        "flat": SlabCfg(proportion=0.15),
        "ramp_up": tg.HfInvertedPyramidSlopedTerrainCfg(
            proportion=0.15, slope_range=(0.0, 0.18), platform_width=1.5, border_width=0.25
        ),  # 10 deg
        "ramp_down": tg.HfPyramidSlopedTerrainCfg(
            proportion=0.15, slope_range=(0.0, 0.18), platform_width=1.5, border_width=0.25
        ),
        "sills": tg.MeshRailsTerrainCfg(
            proportion=0.20, rail_thickness_range=(0.05, 0.10), rail_height_range=(0.002, 0.015), platform_width=2.0
        ),
        "paving": tg.MeshRandomGridTerrainCfg(
            proportion=0.15, grid_width=0.4, grid_height_range=(0.0, 0.010), platform_width=1.5
        ),  # 20 mm steps between slabs
        "gravel": tg.HfRandomUniformTerrainCfg(
            proportion=0.20, noise_range=(0.0, 0.015), noise_step=0.001, downsampled_scale=0.2, border_width=0.25
        ),
    },
)
SURFACE = sim_utils.RigidBodyMaterialCfg(
    friction_combine_mode="multiply",
    restitution_combine_mode="multiply",
    static_friction=1.0,
    dynamic_friction=1.0,
    restitution=0.0,
)

ZING = ArticulationCfg(
    prim_path="{ENV_REGEX_NS}/Robot",
    spawn=sim_utils.UsdFileCfg(usd_path=os.path.join(os.path.dirname(os.path.abspath(__file__)), "zing.usda")),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, mdp.LEG + mdp.WHEEL_R), joint_pos={".*": 0.0}, joint_vel={".*": 0.0}
    ),
    actuators={
        "wheels": ImplicitActuatorCfg(
            joint_names_expr=["wheel_.*"], stiffness=0.0, damping=0.01, effort_limit_sim=mdp.STALL * 1.2
        ),
        # same servo loop as sim/zing.xml: kp 300, kv 6 + joint damping 0.3, 11.8 Nm at the yoke (gear teeth; the servos reach it up to 1.5 rad/s, ARM_SPEED is below that)
        "swing": ImplicitActuatorCfg(
            joint_names_expr=["swing"], stiffness=300.0, damping=6.3, armature=0.02, effort_limit_sim=11.8
        ),
    },
)


@configclass
class SceneCfg(InteractiveSceneCfg):
    terrain = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="generator",
        terrain_generator=ROUGH,
        max_init_terrain_level=2,
        physics_material=SURFACE,
    )
    robot: ArticulationCfg = ZING
    light = AssetBaseCfg(prim_path="/World/light", spawn=sim_utils.DistantLightCfg(intensity=3000.0))


@configclass
class ZingEnvCfg(DirectRLEnvCfg):
    decimation = mdp.SUBSTEPS
    episode_length_s = 20.0
    action_space, observation_space, state_space = 2, mdp.FRAME * mdp.HISTORY, mdp.STATE + 10
    sim: sim_utils.SimulationCfg = sim_utils.SimulationCfg(
        dt=mdp.DT / mdp.SUBSTEPS,
        render_interval=mdp.SUBSTEPS,
        use_newton_actuators=False,
        physics_material=SURFACE,
        physics=NewtonCfg(
            solver_cfg=MJWarpSolverCfg(
                njmax=200,
                nconmax=60,
                cone="pyramidal",
                impratio=1.0,
                integrator="implicitfast",
                use_mujoco_contacts=False,
            ),
            collision_cfg=NewtonCollisionPipelineCfg(max_triangle_pairs=2_500_000),
            num_substeps=2,
            default_shape_cfg=NewtonShapeCfg(margin=0.0, ke=160000.0, kd=1100.0),
        ),
    )  # contact settings proven on Chhaya
    scene: SceneCfg = SceneCfg(num_envs=1024, env_spacing=3.0, replicate_physics=True)
    # commands
    speed, yaw_rate, stand_prob, command_s = 1.0, 1.5, 0.1, (4.0, 8.0)
    # ponytail: front, overhead and behind only. Between the legs (-90 deg) leaves 30 mm to the floor; add it once this balances.
    arm_range = (-0.3, 3.3)
    # domain randomisation, redrawn every episode; set dr = 0 for the nominal robot
    dr = 1.0
    payload, payload_prob, payload_offset = (0.1, 1.5), 0.5, (0.03, 0.02, 0.03)
    mass_scale, com_offset = 0.10, (0.010, 0.005, 0.015)
    friction = (0.4, 1.1)  # dusty floor .. rubber on clean concrete
    strength, speed_scale = (0.8, 1.1), (0.8, 1.05)  # motor spread; battery voltage moves the no-load speed
    gyro_bias, tilt_bias = 0.03, math.radians(1.0)
    push_speed, push_s = 0.5, (4.0, 8.0)


class ZingEnv(DirectRLEnv):
    cfg: ZingEnvCfg

    def __init__(self, cfg, render_mode=None, **kw):
        super().__init__(cfg, render_mode, **kw)
        self.robot = self.scene["robot"]
        n, dev = self.num_envs, self.device
        z = lambda *s: torch.zeros(n, *s, device=dev)
        idx = lambda f, names: torch.tensor(f(names, preserve_order=True)[0], device=dev)
        self.wheels, self.arm = (
            idx(self.robot.find_joints, ["wheel_L", "wheel_R"]),
            idx(self.robot.find_joints, ["swing"]),
        )
        self.bodies = idx(self.robot.find_bodies, ["base", "yoke"])
        d = self.robot.data
        self.m0, self.c0, self.J0 = (
            x.torch[:, self.bodies].clone() for x in (d.body_mass, d.body_com_pos_b, d.body_inertia)
        )
        self.J0 = self.J0.reshape(n, 2, 3, 3)
        self.mu = wp.to_torch(
            self.robot._root_view.get_attribute("shape_material_mu", self.sim.physics_manager.get_model())[:, 0]
        )
        self.a, self.a1, self.a2, self.cmd, self.arm_target = z(2), z(2), z(2), z(3), z(1)
        self.queue, self.delay = z(MAX_DELAY + 1, 2), z().long()
        self.hist, self.noise = z(mdp.HISTORY, mdp.FRAME), mdp.noise_std(dev)
        self.ctx, self.bias = z(10), z(6)
        self.t_cmd, self.t_push, self.track = z(), z(), z(2)

    def draw(self, lo, hi, n):
        return lo + (hi - lo) * torch.rand(n, device=self.device)

    def fields(self):
        d = self.robot.data
        q, qd = d.joint_pos.torch, d.joint_vel.torch
        h = d.root_link_pos_w.torch[:, 2:3] - self.scene.env_origins[:, 2:3]
        return (
            d.root_link_lin_vel_b.torch,
            d.root_link_ang_vel_b.torch,
            d.projected_gravity_b.torch,
            h,
            q[:, self.arm],
            qd[:, self.arm],
            qd[:, self.wheels],
        )

    def clean_frame(self):
        v, w, g, h, q, qd, wh = self.fields()
        return mdp.frame(w, g, self.cmd, self.arm_target, q, qd, wh, self.a)

    def state(self):
        """Simulator truth: the SuperMimic world-model state and, with ctx, the PPO critic input."""
        v, w, g, h, q, qd, wh = self.fields()
        return torch.cat([self.clean_frame(), v, h, q, qd, wh, w, g, self.a1], -1)

    # ---- control
    def _pre_physics_step(self, actions):
        self.a2, self.a1, self.a = self.a1, self.a, actions.clamp(-1, 1).clone()
        goal, step = self.cmd[:, 2:3], mdp.ARM_SPEED * mdp.DT
        self.arm_target += (goal - self.arm_target).clamp(-step, step)

    def _apply_action(self):
        self.queue = torch.cat([self.a[:, None], self.queue[:, :-1]], 1)
        a = self.queue[torch.arange(self.num_envs, device=self.device), self.delay]
        tau = mdp.wheel_torque(a, self.robot.data.joint_vel.torch[:, self.wheels], self.ctx[:, 6:7], self.ctx[:, 7:8])
        self.robot.set_joint_effort_target_index(target=tau, joint_ids=self.wheels)
        self.robot.set_joint_position_target_index(target=self.arm_target, joint_ids=self.arm)

    # ---- task
    def _get_dones(self):
        return mdp.fell(
            self.robot.data.projected_gravity_b.torch
        ), self.episode_length_buf >= self.max_episode_length - 1

    def _get_rewards(self):
        v, w, g, *_ = self.fields()
        speed, yaw = mdp.heading_speed(v, w, g)
        self.track += torch.stack([(speed - self.cmd[:, 0]).abs(), (yaw - self.cmd[:, 1]).abs()], -1) * mdp.DT
        terms = mdp.reward_terms(v, w, g, self.cmd, self.a, self.a1)
        self.extras["log"] = {f"Reward/{k}": x.mean() for k, x in terms.items()}
        return sum(terms.values()) * mdp.DT

    def _get_observations(self):
        # commands and pushes change here: after the reward, before the policy sees the next frame
        self.t_cmd -= mdp.DT
        self.t_push -= mdp.DT
        i = (self.t_cmd <= 0).nonzero().flatten()
        if len(i):
            self._command(i)
        i = (self.t_push <= 0).nonzero().flatten()
        if len(i) and self.cfg.push_speed:
            self._push(i)
        f = self.clean_frame()
        f[:, :6] += self.bias * torch.tensor(mdp.SCALE[:6], device=self.device)
        self.hist = torch.cat([self.hist[:, 1:], (f + torch.randn_like(f) * self.noise)[:, None]], 1)
        return {"policy": self.hist.flatten(1), "critic": torch.cat([self.state(), self.ctx], -1)}

    def _command(self, i):
        c, n = self.cfg, len(i)
        go = (torch.rand(n, device=self.device) > c.stand_prob).float()
        self.cmd[i] = torch.stack(
            [
                self.draw(-c.speed, c.speed, n) * go,
                self.draw(-c.yaw_rate, c.yaw_rate, n) * go,
                self.draw(*c.arm_range, n),
            ],
            -1,
        )
        self.t_cmd[i] = self.draw(*c.command_s, n)

    def _push(self, i):
        vel = self.robot.data.root_link_vel_w.torch[i].clone()
        vel[:, :2] += self.draw(-1, 1, 2 * len(i)).view(-1, 2) * self.cfg.push_speed
        self.robot.write_root_link_velocity_to_sim_index(root_velocity=vel, env_ids=i)
        self.t_push[i] = self.draw(*self.cfg.push_s, len(i))

    def _reset_idx(self, env_ids):
        i = (
            torch.arange(self.num_envs, device=self.device)
            if env_ids is None
            else torch.as_tensor(env_ids, device=self.device).long()
        )
        c, n, u = self.cfg, len(i), lambda *s: 2 * torch.rand(*s, device=self.device) - 1
        seconds = (self.episode_length_buf[i] * mdp.DT).clamp(min=mdp.DT)
        err = self.track[i] / seconds[:, None]
        terrain = self.scene.terrain
        if terrain is not None and terrain.cfg.terrain_generator.curriculum and self.common_step_counter > 0:
            good = self.reset_time_outs[i] & (err[:, 0] < 0.25)
            terrain.update_env_origins(i, good, self.reset_terminated[i])
            level = terrain.terrain_levels.float().mean()
        else:
            level = torch.zeros(())
        super()._reset_idx(i)
        self.extras.setdefault("log", {}).update(
            {
                "Episode/fell": self.reset_terminated[i].float().mean(),
                "Episode/speed_error": err[:, 0].mean(),
                "Episode/yaw_error": err[:, 1].mean(),
                "Episode/terrain_level": level,
            }
        )
        # ---- a new robot: masses, payload, floor, motors, sensors
        load = self.draw(*c.payload, n) * (torch.rand(n, device=self.device) < c.payload_prob) * (c.dr > 0)
        k = 1 + c.dr * c.mass_scale * u(n, 2)
        m, J = self.m0[i] * k, self.J0[i] * k[..., None, None]
        com = self.c0[i].clone()
        com[:, 0] += c.dr * u(n, 3) * torch.tensor(c.com_offset, device=self.device)
        rp = torch.tensor(mdp.PAD, device=self.device) + c.dr * u(n, 3) * torch.tensor(
            c.payload_offset, device=self.device
        )
        m[:, 1], com[:, 1], J[:, 1] = mdp.add_payload(m[:, 1].clone(), com[:, 1].clone(), J[:, 1].clone(), load, rp)
        self.robot.set_masses_index(masses=m, body_ids=self.bodies, env_ids=i)
        self.robot.set_coms_index(coms=com, body_ids=self.bodies, env_ids=i)
        self.robot.set_inertias_index(inertias=J.reshape(n, 2, 9), body_ids=self.bodies, env_ids=i)
        mid = lambda r: self.draw(*r, n) if c.dr else torch.ones(n, device=self.device)
        mu, strength, speed_scale = mid(c.friction), mid(c.strength), mid(c.speed_scale)
        self.mu[i] = mu[:, None].expand(-1, self.mu.shape[1])
        self._shape_changed()
        self.delay[i] = torch.randint(0, MAX_DELAY + 1, (n,), device=self.device) if c.dr else 0
        self.bias[i] = c.dr * u(n, 6) * torch.tensor([c.gyro_bias] * 3 + [c.tilt_bias] * 3, device=self.device)
        self.ctx[i] = torch.cat(
            [
                load[:, None],
                com[:, 0],
                k[:, :1],
                mu[:, None],
                strength[:, None],
                speed_scale[:, None],
                self.delay[i, None] / MAX_DELAY,
                com[:, 1, :1],
            ],
            -1,
        )
        # ---- start pose: leaned so it is balanced, with a small error to recover from
        self._command(i)
        q = self.draw(*c.arm_range, n)
        self.arm_target[i] = q[:, None]
        th = mdp.rest_pitch(m[:, 0], com[:, 0], m[:, 1], com[:, 1], q) + 0.08 * u(n)
        yaw = math.pi * u(n)
        cy, sy, ct, st = (yaw / 2).cos(), (yaw / 2).sin(), (th / 2).cos(), (th / 2).sin()
        pos = self.scene.env_origins[i] + torch.stack(
            [0.3 * u(n), 0.3 * u(n), mdp.WHEEL_R + mdp.LEG * th.cos() + 0.015], -1
        )
        pose = torch.cat(
            [pos, torch.stack([-sy * st, cy * st, sy * ct, cy * ct], -1)], -1
        )  # Rz(yaw) Ry(pitch), x y z w
        jp = torch.zeros(n, self.robot.num_joints, device=self.device)
        jp[:, self.arm] = q[:, None]
        self.robot.write_root_link_pose_to_sim_index(root_pose=pose, env_ids=i)
        self.robot.write_root_link_velocity_to_sim_index(root_velocity=torch.zeros(n, 6, device=self.device), env_ids=i)
        self.robot.write_joint_position_to_sim_index(position=jp, env_ids=i)
        self.robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(jp), env_ids=i)
        for b in (self.a, self.a1, self.a2, self.queue, self.hist, self.track):
            b[i] = 0
        self.t_push[i] = self.draw(*c.push_s, n)

    def _shape_changed(self):
        from newton import ModelFlags

        self.sim.physics_manager.add_model_change(ModelFlags.SHAPE_PROPERTIES)
