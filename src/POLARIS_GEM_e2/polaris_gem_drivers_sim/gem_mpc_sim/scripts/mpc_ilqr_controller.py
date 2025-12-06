#!/usr/bin/env python3

import numpy as np
import torch
import json
import os
from scipy.interpolate import CubicSpline
from typing import Tuple, List, Optional


class MPCConfig:
    
    MODEL_PATH = "/opt/steerai_ws/src/POLARIS_GEM_e2/polaris_gem_drivers_sim/gem_mpc_sim/models/best_model.pt"
    SCALER_PATH = "/opt/steerai_ws/src/POLARIS_GEM_e2/polaris_gem_drivers_sim/gem_mpc_sim/models/standard_scaler_params_fc.json"
    
    HORIZON = 16
    DT = 0.05
    MAX_ITERATIONS = 6
    WHEELBASE = 1.75
    
    MU_INIT = 0.001
    MU_MIN = 1e-6
    MU_MAX = 1e6
    MU_FACTOR = 2.0
    
    ACCEL_MIN = 0.0
    ACCEL_MAX = 1.0
    STEERING_RATE_MIN = np.deg2rad(-60.0)
    STEERING_RATE_MAX = np.deg2rad(60.0)
    
    VELOCITY_MIN = 0.0
    VELOCITY_MAX = 5.6
    STEERING_ANGLE_MIN = np.deg2rad(-35)
    STEERING_ANGLE_MAX = np.deg2rad(35)
    
    WEIGHT_CROSS_TRACK = 9.8
    WEIGHT_HEADING = 8.0
    WEIGHT_VELOCITY = 0.5
    WEIGHT_CROSS_TRACK_RATE = 8.5
    WEIGHT_HEADING_RATE = 6.5
    WEIGHT_VELOCITY_RATE = 0.0
    WEIGHT_ACTUAL_VEL = 0.0
    WEIGHT_STEERING_RATE = 1.0
    WEIGHT_STEERING_ANGLE = 0.5
    WEIGHT_ACCEL = 1.0
    WEIGHT_STEER_RATE = 3.0
    
    COST_REDUCTION_THRESHOLD = 1e-4
    LINE_SEARCH_MAX_ATTEMPTS = 10
    LINE_SEARCH_DECAY = 0.5
    FINITE_DIFF_EPSILON = 1e-4
    DEVICE = 'cpu'
    
    @classmethod
    def get_state_cost_matrix(cls):
        return np.diag([
            cls.WEIGHT_CROSS_TRACK,
            cls.WEIGHT_HEADING,
            cls.WEIGHT_VELOCITY,
            cls.WEIGHT_CROSS_TRACK_RATE,
            cls.WEIGHT_HEADING_RATE,
            cls.WEIGHT_VELOCITY_RATE,
            cls.WEIGHT_ACTUAL_VEL,
            cls.WEIGHT_STEERING_RATE,
            cls.WEIGHT_STEERING_ANGLE
        ])
    
    @classmethod
    def get_control_cost_matrix(cls):
        return np.diag([
            cls.WEIGHT_ACCEL,
            cls.WEIGHT_STEER_RATE
        ])
    
    @classmethod
    def get_control_limits(cls):
        u_min = np.array([cls.ACCEL_MIN, cls.STEERING_RATE_MIN])
        u_max = np.array([cls.ACCEL_MAX, cls.STEERING_RATE_MAX])
        return u_min, u_max
    
    @classmethod
    def print_config(cls):
        print("="*60)
        print(f"MPC CONFIGURATION: {cls.__name__}")
        print("="*60)
        print(f"Horizon: {cls.HORIZON} | dt: {cls.DT}s | Max iter: {cls.MAX_ITERATIONS}")
        print(f"Weights - Track: {cls.WEIGHT_CROSS_TRACK} | Head: {cls.WEIGHT_HEADING} | Vel: {cls.WEIGHT_VELOCITY}")
        print(f"Control - Accel: {cls.WEIGHT_ACCEL} | Steer: {cls.WEIGHT_STEER_RATE}")
        print("="*60)


class DataDrivenMPCController:
    
    def __init__(
        self,
        model_path: str = None,
        scaler_path: str = None,
        config: type = MPCConfig,
        device: str = None
    ):
        self.config = config
        self.horizon = config.HORIZON
        self.dt = config.DT
        self.L = config.WHEELBASE
        self.max_iterations = config.MAX_ITERATIONS
        self.mu = config.MU_INIT
        self.mu_min = config.MU_MIN
        self.mu_max = config.MU_MAX
        self.mu_factor = config.MU_FACTOR
        
        device = device or config.DEVICE
        self.device = torch.device(device)
        model_path = model_path or config.MODEL_PATH
        scaler_path = scaler_path or config.SCALER_PATH
        
        self.model = torch.jit.load(model_path, map_location=self.device)
        self.model.eval()
        print(f"✅ Model loaded from: {model_path}")
        
        with open(scaler_path, 'r') as f:
            scaler_data = json.load(f)
        
        self.X_mean = np.array(scaler_data['X_scaler']['mean'])
        self.X_scale = np.array(scaler_data['X_scaler']['scale'])
        self.Y_mean = np.array(scaler_data['Y_scaler']['mean'])
        self.Y_scale = np.array(scaler_data['Y_scaler']['scale'])
        print(f"✅ StandardScaler loaded from: {scaler_path}")
        
        self.u_min, self.u_max = config.get_control_limits()
        self.A = config.get_state_cost_matrix()
        self.B = config.get_control_cost_matrix()
        
        print(f"✅ MPC Controller initialized with {config.__name__}")
        print(f"   Horizon: {self.horizon}, dt: {self.dt}s, Max iterations: {self.max_iterations}")
    
    def scale_input(self, x: np.ndarray) -> np.ndarray:
        return (x - self.X_mean) / self.X_scale
    
    def unscale_output(self, y: np.ndarray) -> np.ndarray:
        return y * self.Y_scale + self.Y_mean
    
    def clip_control(self, u: np.ndarray) -> np.ndarray:
        return np.clip(u, self.u_min, self.u_max)
    
    def learned_dynamics(self, state: np.ndarray, control: np.ndarray) -> np.ndarray:
        v_curr = state[6]
        phi_dot_curr = state[7]
        a = control[0]
        phi_dot_cmd = control[1]
        v_cmd = v_curr + a * self.dt
        
        model_input = np.array([
            v_curr,
            phi_dot_curr,
            v_cmd,
            phi_dot_cmd
        ])
        
        model_input_scaled = self.scale_input(model_input)
        
        with torch.no_grad():
            input_tensor = torch.tensor(model_input_scaled, dtype=torch.float32, device=self.device).unsqueeze(0)
            output_scaled = self.model(input_tensor).cpu().numpy()[0]
        
        output = self.unscale_output(output_scaled)
        v_next = output[0]
        phi_dot_next = output[1]
        phi_curr = state[8]
        phi_next = phi_curr + phi_dot_next * self.dt
        
        return np.array([v_next, phi_next])
    
    def compute_error_state(
        self,
        position: np.ndarray,
        heading: float,
        velocity: float,
        steering: float,
        steering_rate: float,
        reference_spline: CubicSpline,
        reference_velocity_spline: CubicSpline,
        s_ref: float
    ) -> np.ndarray:
        ref_pos = reference_spline(s_ref)
        ref_vel = reference_velocity_spline(s_ref)
        ref_derivative = reference_spline.derivative()(s_ref)
        ref_heading = np.arctan2(ref_derivative[1], ref_derivative[0])
        
        dx = position[0] - ref_pos[0]
        dy = position[1] - ref_pos[1]
        d_e = dx * np.sin(ref_heading) - dy * np.cos(ref_heading)
        theta_e = self.normalize_angle(heading - ref_heading)
        v_e = velocity - ref_vel
        
        d_e_dot = velocity * np.sin(theta_e)
        theta_e_dot = velocity * np.tan(steering) / self.L - ref_vel * 0.0
        v_e_dot = 0.0
        
        error_state = np.array([
            d_e,
            theta_e,
            v_e,
            d_e_dot,
            theta_e_dot,
            v_e_dot,
            velocity,
            steering_rate,
            steering
        ])
        
        return error_state
    
    @staticmethod
    def normalize_angle(angle: float) -> float:
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle
    
    def error_dynamics(self, psi: np.ndarray, u: np.ndarray, v_ref: float) -> np.ndarray:
        d_e = psi[0]
        theta_e = psi[1]
        v_e = psi[2]
        d_e_dot = psi[3]
        theta_e_dot = psi[4]
        v_e_dot = psi[5]
        v = psi[6]
        phi_dot = psi[7]
        phi = psi[8]
        
        next_state = self.learned_dynamics(psi, u)
        v_next = next_state[0]
        phi_next = next_state[1]
        
        d_e_next = d_e + d_e_dot * self.dt
        theta_e_next = theta_e + theta_e_dot * self.dt
        v_e_next = v_e + v_e_dot * self.dt
        
        d_e_dot_next = (v_e + v_e_dot * self.dt + v_ref) * np.sin(theta_e + theta_e_dot * self.dt)
        theta_e_dot_next = (v_e + v_e_dot * self.dt + v_ref) * np.tan(phi + phi_dot * self.dt) / self.L
        v_e_dot_next = (v_next - v) / self.dt
        phi_dot_next = u[1]
        
        psi_next = np.array([
            d_e_next,
            theta_e_next,
            v_e_next,
            d_e_dot_next,
            theta_e_dot_next,
            v_e_dot_next,
            v_next,
            phi_dot_next,
            phi_next
        ])
        
        return psi_next
    
    def stage_cost(self, psi: np.ndarray, u: np.ndarray) -> float:
        return psi.T @ self.A @ psi + u.T @ self.B @ u
    
    def terminal_cost(self, psi: np.ndarray) -> float:
        return psi.T @ self.A @ psi
    
    def compute_derivatives_numerical(
        self,
        psi: np.ndarray,
        u: np.ndarray,
        v_ref: float,
        epsilon: float = 1e-4
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        n_state = len(psi)
        n_control = len(u)
        
        f_x = np.zeros((n_state, n_state))
        f_u = np.zeros((n_state, n_control))
        l_x = np.zeros(n_state)
        l_u = np.zeros(n_control)
        l_xx = np.zeros((n_state, n_state))
        l_uu = np.zeros((n_control, n_control))
        l_ux = np.zeros((n_control, n_state))
        
        f_nom = self.error_dynamics(psi, u, v_ref)
        
        for i in range(n_state):
            psi_plus = psi.copy()
            psi_plus[i] += epsilon
            f_plus = self.error_dynamics(psi_plus, u, v_ref)
            f_x[:, i] = (f_plus - f_nom) / epsilon
        
        for i in range(n_control):
            u_plus = u.copy()
            u_plus[i] += epsilon
            f_plus = self.error_dynamics(psi, u_plus, v_ref)
            f_u[:, i] = (f_plus - f_nom) / epsilon
        
        l_x = 2 * self.A @ psi
        l_u = 2 * self.B @ u
        l_xx = 2 * self.A
        l_uu = 2 * self.B
        l_ux = np.zeros((n_control, n_state))
        
        return f_x, f_u, l_x, l_u, l_xx, l_uu, l_ux
    
    def backward_pass(
        self,
        trajectory_states: List[np.ndarray],
        trajectory_controls: List[np.ndarray],
        reference_velocities: List[float]
    ) -> Tuple[List[np.ndarray], List[np.ndarray], float]:
        N = len(trajectory_states)
        n_state = len(trajectory_states[0])
        n_control = len(trajectory_controls[0])
        
        k_sequence = [np.zeros(n_control) for _ in range(N-1)]
        K_sequence = [np.zeros((n_control, n_state)) for _ in range(N-1)]
        
        psi_N = trajectory_states[-1]
        V_x = 2 * self.A @ psi_N
        V_xx = 2 * self.A
        expected_cost_reduction = 0.0
        
        for i in range(N-2, -1, -1):
            psi_i = trajectory_states[i]
            u_i = trajectory_controls[i]
            v_ref = reference_velocities[i]
            
            f_x, f_u, l_x, l_u, l_xx, l_uu, l_ux = self.compute_derivatives_numerical(
                psi_i, u_i, v_ref
            )
            
            V_x_reg = V_x + self.mu * np.ones(n_state)
            V_xx_reg = V_xx + self.mu * np.eye(n_state)
            
            Q_x = l_x + f_x.T @ V_x_reg
            Q_u = l_u + f_u.T @ V_x_reg
            Q_xx = l_xx + f_x.T @ V_xx_reg @ f_x
            Q_uu = l_uu + f_u.T @ V_xx_reg @ f_u
            Q_ux = l_ux + f_u.T @ V_xx_reg @ f_x
            
            Q_u_reg = Q_u
            Q_uu_reg = Q_uu
            Q_ux_reg = Q_ux
            
            try:
                Q_uu_inv = np.linalg.inv(Q_uu_reg)
            except np.linalg.LinAlgError:
                Q_uu_reg += self.mu * np.eye(n_control)
                Q_uu_inv = np.linalg.inv(Q_uu_reg)
            
            k_i = -Q_uu_inv @ Q_u_reg
            K_i = -Q_uu_inv @ Q_ux_reg
            
            k_sequence[i] = k_i
            K_sequence[i] = K_i
            
            V_x = Q_x + K_i.T @ Q_uu @ k_i + K_i.T @ Q_u + Q_ux.T @ k_i
            V_xx = Q_xx + K_i.T @ Q_uu @ K_i + K_i.T @ Q_ux + Q_ux.T @ K_i
            expected_cost_reduction += Q_u.T @ k_i + 0.5 * k_i.T @ Q_uu @ k_i
        
        return k_sequence, K_sequence, expected_cost_reduction
    
    def forward_pass(
        self,
        initial_state: np.ndarray,
        trajectory_states: List[np.ndarray],
        trajectory_controls: List[np.ndarray],
        k_sequence: List[np.ndarray],
        K_sequence: List[np.ndarray],
        reference_velocities: List[float],
        alpha: float = 1.0
    ) -> Tuple[List[np.ndarray], List[np.ndarray], float]:
        N = len(trajectory_states)
        new_states = [initial_state]
        new_controls = []
        new_cost = 0.0
        
        for i in range(N-1):
            psi_i = new_states[i]
            psi_bar_i = trajectory_states[i]
            u_bar_i = trajectory_controls[i]
            
            u_i = u_bar_i + alpha * k_sequence[i] + K_sequence[i] @ (psi_i - psi_bar_i)
            u_i = self.clip_control(u_i)
            psi_next = self.error_dynamics(psi_i, u_i, reference_velocities[i])
            
            new_states.append(psi_next)
            new_controls.append(u_i)
            new_cost += self.stage_cost(psi_i, u_i)
        
        new_cost += self.terminal_cost(new_states[-1])
        return new_states, new_controls, new_cost
    
    def solve(
        self,
        initial_state: np.ndarray,
        reference_spline: CubicSpline,
        reference_velocity_spline: CubicSpline,
        initial_controls: Optional[List[np.ndarray]] = None
    ) -> Tuple[List[np.ndarray], List[np.ndarray]]:
        if initial_controls is None:
            trajectory_controls = [np.zeros(2) for _ in range(self.horizon - 1)]
        else:
            trajectory_controls = initial_controls
        
        trajectory_states = [initial_state]
        reference_velocities = []
        
        for i in range(self.horizon - 1):
            v_ref = reference_velocity_spline(i * self.dt)
            reference_velocities.append(v_ref)
            psi_next = self.error_dynamics(trajectory_states[-1], trajectory_controls[i], v_ref)
            trajectory_states.append(psi_next)
        
        current_cost = sum(
            self.stage_cost(trajectory_states[i], trajectory_controls[i])
            for i in range(self.horizon - 1)
        ) + self.terminal_cost(trajectory_states[-1])
        
        print(f"Initial cost: {current_cost:.4f}")
        
        for iteration in range(self.max_iterations):
            k_seq, K_seq, expected_reduction = self.backward_pass(
                trajectory_states, trajectory_controls, reference_velocities
            )
            
            alpha = 1.0
            best_cost = current_cost
            best_states = None
            best_controls = None
            
            for _ in range(10):
                new_states, new_controls, new_cost = self.forward_pass(
                    initial_state, trajectory_states, trajectory_controls,
                    k_seq, K_seq, reference_velocities, alpha
                )
                
                if new_cost < current_cost:
                    best_cost = new_cost
                    best_states = new_states
                    best_controls = new_controls
                    break
                else:
                    alpha *= 0.5
            
            if best_states is not None:
                trajectory_states = best_states
                trajectory_controls = best_controls
                cost_reduction = current_cost - best_cost
                current_cost = best_cost
                
                if cost_reduction < 1e-4:
                    break
                
                self.mu = max(self.mu_min, self.mu / self.mu_factor)
            else:
                self.mu = min(self.mu_max, self.mu * self.mu_factor)
                print(f"Iteration {iteration + 1}: Increased regularization to {self.mu:.2e}")
        
        return trajectory_states, trajectory_controls


def create_reference_trajectory(waypoints: np.ndarray, velocities: np.ndarray) -> Tuple[CubicSpline, CubicSpline]:
    M = len(waypoints)
    s = np.linspace(0, 1, M)
    position_spline = CubicSpline(s, waypoints, bc_type='natural')
    velocity_spline = CubicSpline(s, velocities, bc_type='natural')
    return position_spline, velocity_spline


if __name__ == "__main__":
    print("\n📋 MPC CONFIGURATION:")
    MPCConfig.print_config()
