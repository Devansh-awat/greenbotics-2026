function names = rule_names()
% rule_names  Rule codes used by the robot-logic files. Index = code + 1.
%   0 none   1 wall   2 red   3 green
%   4 close:red   5 close:green   6 close:magenta
%   7 hold:red    8 hold:green   (surprise-rule test code, only in the logs)
names = {'none','wall','red','green','close:red','close:green','close:magenta', ...
         'hold:red','hold:green'};
end
