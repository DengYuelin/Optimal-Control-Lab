function cases = timing_cases()
    % TIMING_CASES   Change one setting relative to the indicated parent case.
    % Ts applies to both PID loops. Delay is applied to the command pair once.
    % A missed deadline discards one output pair after the PID has updated.
    recipe = {
        "ideal",    "none",  40,  0, "ideal", inf
        "rate",     "tick",  40,  0, "rate",  inf
        "tick",     "ideal", 40,  0, "tick",  inf
        "lag",      "tick",  40,  0, "lag",   inf
        "servo",    "lag",   40,  0, "servo", inf
        "fast",     "ideal", 20,  0, "ideal", inf
        "slow",     "ideal", 80,  0, "ideal", inf
        "queue",    "ideal", 40, 80, "ideal", inf
        "miss",     "ideal", 40,  0, "ideal", 28.5
        "servo20",  "servo", 20,  0, "servo", inf
        "servo80",  "servo", 80,  0, "servo", inf
        "servoQ",   "servo", 40, 80, "servo", inf
        "servoMiss","servo", 40,  0, "servo", 28.5
    };
    cases = cell2struct(recipe,{'id','parent','periodMs','delayMs','mode','missAt'},2);
end
