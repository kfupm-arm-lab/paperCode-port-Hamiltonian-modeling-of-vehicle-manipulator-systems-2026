function  R = Exp_SO3(axis,angle)
omgmat = VecToso3(axis);
R = eye(3) + sin(angle) * omgmat + (1 - cos(angle)) * omgmat * omgmat;