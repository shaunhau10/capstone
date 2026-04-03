# Copyright (c) 2024-2025, Muammer Bay (LycheeAI), Louis Le Lay
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause
#
# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import (
    RslRlOnPolicyRunnerCfg,
    RslRlPpoActorCriticCfg,
    RslRlPpoAlgorithmCfg,
)


# @configclass
# class LiftCubePPORunnerCfg(RslRlOnPolicyRunnerCfg):
#     num_steps_per_env = 24   
#     max_iterations = 3000
#     save_interval = 50
#     experiment_name = "lift"
#     empirical_normalization = True
#     policy = RslRlPpoActorCriticCfg(
#         init_noise_std=1.0,
#         actor_hidden_dims=[256, 128, 64],
#         critic_hidden_dims=[256, 128, 64], 
#         activation="elu",
#     )
#     algorithm = RslRlPpoAlgorithmCfg(
#         value_loss_coef=1.0,
#         use_clipped_value_loss=True,
#         clip_param=0.2,
#         entropy_coef=0.006,    
#         num_learning_epochs=5,
#         num_mini_batches=4,
#         learning_rate=1.0e-4,  
#         schedule="adaptive",
#         gamma=0.98,
#         lam=0.95,
#         desired_kl=0.01,
#         max_grad_norm=1.0,
#     )

@configclass
class LiftCubePPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24   
    # num_steps_per_env = 48  #A1 done
    # num_steps_per_env = 72  #A1.2 done 
    max_iterations = 3000
    save_interval = 50
    experiment_name = "lift"
    empirical_normalization = True ## False
    policy = RslRlPpoActorCriticCfg(
        init_noise_std=1.0,
        # actor_hidden_dims=[256, 128, 64],
        # critic_hidden_dims=[256, 128, 64], 
        # actor_hidden_dims=[128, 64, 32], #B1 done
        # critic_hidden_dims=[128, 64, 32], #B1 done
        # actor_hidden_dims=[512, 256, 128], #B1.2 done
        # critic_hidden_dims=[512, 256, 128], #B1.2 done
        # actor_hidden_dims=[256, 128, 64], #B2 done
        # critic_hidden_dims=[512, 256, 128], #B2 done
        actor_hidden_dims=[512, 256, 128], #B2.2 done
        critic_hidden_dims=[256, 128, 64], #B2.2 done
        activation="elu",
    )
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        # clip_param=0.1, #C1 done
        # clip_param=0.3, #C1.2 done
        entropy_coef=0.006,    
        # entropy_coef=0.008,   #A2 done
        # entropy_coef=0.004,   #A2.2 done
        num_learning_epochs=5,
        # num_learning_epochs=10, #C2 done
        # num_learning_epochs=15, #C2.2 done
        num_mini_batches=4,
        learning_rate=1.0e-4,  
        # learning_rate=3.0e-4, #A3 done
        # learning_rate=5.0e-4, #A3.2 done
        schedule="adaptive",
        gamma=0.98,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )