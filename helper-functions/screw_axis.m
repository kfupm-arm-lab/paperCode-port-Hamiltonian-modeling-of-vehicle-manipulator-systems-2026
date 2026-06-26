function S = screw_axis(n_hat,r)

S = [n_hat;cross(r,n_hat)];

end