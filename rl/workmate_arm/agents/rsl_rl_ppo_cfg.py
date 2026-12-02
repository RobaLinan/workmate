"""WorkMate 任务的 PPO 配置（RSL-RL 官方 OnPolicyRunner）。"""

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg


@configclass
class WorkmateReachPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24  # 每次迭代每个环境采 24 个控制步（1.2 s）
    max_iterations = 300
    save_interval = 50
    experiment_name = "workmate_reach"
    empirical_normalization = True
    clip_actions = 1.0
    policy = RslRlPpoActorCriticCfg(
        init_noise_std=1.0,
        actor_obs_normalization=True,
        critic_obs_normalization=True,
        actor_hidden_dims=[256, 128, 64],
        critic_hidden_dims=[256, 128, 64],
        activation="elu",
    )
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.01,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=3.0e-4,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )


@configclass
class WorkmateHeightPPORunnerCfg(WorkmateReachPPORunnerCfg):
    experiment_name = "workmate_height"
    # 前侧任务动作饱和会导致 KL 变小，adaptive 调度会把 lr 放大到 1e-2 导致发散，改用固定 lr
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.002,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=3.0e-4,
        schedule="fixed",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )

@configclass
class WorkmateGazePPORunnerCfg(WorkmateHeightPPORunnerCfg):
    max_iterations = 600
    experiment_name = "workmate_gaze"
