import os
import numpy as np


class QLearningAgent:
    """Tabular Q-Learning agent using pure NumPy."""

    def __init__(
        self,
        num_states: int = 81,
        num_actions: int = 5,
        alpha: float = 0.15,
        gamma: float = 0.95,
        epsilon: float = 0.25,
        epsilon_min: float = 0.05,
        epsilon_decay: float = 0.995,
    ) -> None:
        self.num_states = num_states
        self.num_actions = num_actions
        self.alpha = alpha
        self.gamma = gamma
        self.epsilon = epsilon
        self.epsilon_min = epsilon_min
        self.epsilon_decay = epsilon_decay
        self.q_table = np.zeros((num_states, num_actions), dtype=np.float64)

    def select_action(self, state: int, explore: bool = True) -> int:
        if explore and np.random.random() < self.epsilon:
            return int(np.random.randint(self.num_actions))
        return int(np.argmax(self.q_table[state]))

    def update(self, state: int, action: int, reward: float, next_state: int, done: bool) -> None:
        target = reward if done else reward + self.gamma * float(np.max(self.q_table[next_state]))
        self.q_table[state, action] += self.alpha * (target - self.q_table[state, action])

    def decay_epsilon(self) -> None:
        self.epsilon = max(self.epsilon_min, self.epsilon * self.epsilon_decay)

    def save(self, path: str) -> None:
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        np.save(path, self.q_table)

    def load(self, path: str) -> bool:
        if os.path.exists(path):
            self.q_table = np.load(path)
            return True
        return False
