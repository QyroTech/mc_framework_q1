# -*- coding: utf-8 -*-
"""
Transition rule validator.
Maps to C++ src/use_cases/transition_validator.cpp

Pure rule checking — no side effects, no IO.
Uses BFS shortest-path routing from the original ActionRuler.
"""
from collections import deque
from typing import Dict, List, Optional, Set

from loguru import logger

from ..common.config_types import TransitionRules


class ActionRuler:
    """
    Directed graph of action transitions with BFS shortest-path routing.
    Ported from Python action_ruler.py ActionRuler class.
    """

    class Action:
        def __init__(self, name: str):
            self.name = name
            self.next_actions: Set[str] = set()

    def __init__(self):
        self.actions: Dict[str, "ActionRuler.Action"] = {}
        self.shortest_paths: Dict[str, Dict[str, List[str]]] = {}
        self.skip_actions: Set[str] = set()
        self.priority_actions: Dict[str, str] = {}

    def add_action(self, name: str):
        if name not in self.actions:
            self.actions[name] = self.Action(name)

    def add_edge(self, from_action: str, to_action: str):
        if from_action == to_action:
            return
        self.add_action(from_action)
        self.add_action(to_action)
        self.actions[from_action].next_actions.add(to_action)

    def allow_all_to(self, name: str):
        self.add_action(name)
        for action in self.actions.values():
            action.next_actions.add(name)

    def check_action_exist(self, name: str) -> bool:
        return name in self.actions

    def set_skip_action(self, skip_action: str):
        self.skip_actions.add(skip_action)

    def set_priority_action(self, current_action: str, priority_action: str):
        self.priority_actions[current_action] = priority_action

    def should_skip_action(self, action: str, target: str) -> bool:
        return (action in self.skip_actions) and (action != target)

    def compute_shortest_path(self, start: str, target: str, max_depth: int = 100):
        if not self.check_action_exist(start):
            return

        # Check direct connection
        if target in self.actions[start].next_actions:
            if start not in self.shortest_paths:
                self.shortest_paths[start] = {}
            self.shortest_paths[start][target] = [target]
            logger.debug(f"Found direct path: {start} → {target}")
            return

        to_visit = deque([(start, 0)])
        paths = {start: []}
        visited = {start}

        while to_visit:
            current, depth = to_visit.popleft()
            if depth > max_depth:
                continue

            current_action_obj = self.actions[current]
            next_actions_set = set(current_action_obj.next_actions)
            priority_neighbor = self.priority_actions.get(current)

            # Direct jump check
            if target in next_actions_set:
                final_path = list(paths[current]) + [target]
                if start not in self.shortest_paths:
                    self.shortest_paths[start] = {}
                self.shortest_paths[start][target] = final_path
                logger.debug(f"Found path: {start} → {' → '.join(final_path)}")
                return

            # Build neighbors list (priority actions first)
            neighbors = []
            if priority_neighbor and not self.should_skip_action(priority_neighbor, target):
                neighbors.append(priority_neighbor)

            for neighbor in next_actions_set:
                if priority_neighbor and neighbor == priority_neighbor:
                    continue
                if not self.should_skip_action(neighbor, target):
                    neighbors.append(neighbor)

            for next_action in neighbors:
                if next_action == start:
                    continue

                new_path_length = len(paths[current]) + 1
                if next_action not in paths or new_path_length < len(paths[next_action]):
                    paths[next_action] = list(paths[current]) + [next_action]

                    if next_action == target:
                        if start not in self.shortest_paths:
                            self.shortest_paths[start] = {}
                        self.shortest_paths[start][target] = paths[next_action]
                        logger.debug(f"Found path: {start} → {' → '.join(paths[next_action])}")
                        return

                    if next_action not in visited:
                        visited.add(next_action)
                        to_visit.append((next_action, depth + 1))

        if start not in self.shortest_paths:
            self.shortest_paths[start] = {}
        self.shortest_paths[start][target] = []
        logger.error(f"Failed to find path from {start} to {target}")

    def get_next_action(self, current: str, target: str) -> Optional[str]:
        if not current:
            if self.check_action_exist(target):
                return target
            return None

        if not self.check_action_exist(current) or not self.check_action_exist(target):
            return None

        # Recompute if not cached
        if current not in self.shortest_paths or target not in self.shortest_paths.get(current, {}):
            self.compute_shortest_path(current, target)

        path = self.shortest_paths.get(current, {}).get(target, [])
        if not path:
            return None

        return path[0]


class TransitionValidator:
    """
    Pure transition rule validation.
    Combines allow/deny rules with BFS path routing.
    """

    def __init__(self, rules: TransitionRules):
        self._rules = rules
        self._ruler = ActionRuler()
        self._action_set: Set[str] = set()
        self._build_graph(rules)

    def _build_graph(self, rules: TransitionRules):
        """Build the transition graph from rules config."""
        # Collect all action names from action_rules
        for action_name in rules.action_rules:
            self._action_set.add(action_name)
            for next_action in rules.action_rules[action_name]:
                self._action_set.add(next_action)

        # Build edges from action_rules
        for action, next_actions in rules.action_rules.items():
            for next_action in next_actions:
                self._ruler.add_edge(action, next_action)

        # Common rules
        for action in rules.allow_all_switch_to:
            self._ruler.allow_all_to(action)
            self._ruler.set_skip_action(action)

        for action in rules.allow_switch_to_all:
            self._action_set.add(action)
            for next_action in self._action_set:
                self._ruler.add_edge(action, next_action)

        logger.info(f"TransitionValidator: {len(self._action_set)} actions, "
                     f"{sum(len(a.next_actions) for a in self._ruler.actions.values())} edges")

    def is_transition_allowed(self, current: str, target: str) -> bool:
        """Check if transition from current to target is allowed."""
        # Initial state (empty) allows any transition
        if not current:
            return True

        # allow_all_switch_to: any action can transition to these targets
        if target in self._rules.allow_all_switch_to:
            return True

        # allow_switch_to_all: these sources can transition to any target
        if current in self._rules.allow_switch_to_all:
            return True

        # action_rules: specific rules
        if current in self._rules.action_rules:
            if target in self._rules.action_rules[current]:
                return True

        return False

    def get_next_action(self, current: str, target: str) -> Optional[str]:
        """Get the next action on the shortest path from current to target."""
        return self._ruler.get_next_action(current, target)

    def get_action_list(self) -> List[str]:
        """Get sorted list of all known actions."""
        return sorted(list(self._action_set))

    @property
    def safety_actions(self) -> Set[str]:
        """Safety actions (skip_actions = allow_all_switch_to)."""
        return self._ruler.skip_actions
