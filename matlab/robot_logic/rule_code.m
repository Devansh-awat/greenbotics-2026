function code = rule_code(name)
% rule_code  Text rule label (as logged by the robot) -> number. See rule_names.m.
code = find(strcmp(rule_names(), name), 1) - 1;
if isempty(code), code = -1; end     % a label this code does not know
end
