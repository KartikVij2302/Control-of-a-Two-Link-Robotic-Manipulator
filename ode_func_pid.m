function rhs = ode_func_pid(t,x)
    rhs = zeros(6,1);
    m1 = 10; m2 = 5; l1 = 0.2; l2 = 0.1; g = 9.81;
    set_q1 = 0; set_q2 = 0; kp1 = 100;kd1 = 150;ki1 = 200; kp2 = 300; kd2 = 200; ki2 = 200;

    e = zeros(2,1); 
    e(1) = set_q1 - x(1); 
    e(2) = set_q2 - x(2);
    e_der = zeros(2,1); e_der(1) = -x(3); e_der(2) = -x(4);
    % disp(size(e_der));

    M11 = (m1 + m2)*(l1)^2 + m2*l2*(l2+2*l1*cos(x(2)));
    M12 = m2*l2*(l2+l1*cos(x(2)));
    M22 = m2*l2^2;
    M = [M11 M12; M12 M22];
    M = inv(M);

    C11 = -m2*l2*l1*sin(x(2))*x(4);
    C12 = -m2*l1*l2*sin(x(2))*(x(3)+x(4));
    C21 = 0;
    C22 = m2*l1*l2*sin(x(2))*x(4);
    C = [C11 C12; C21 C22];


    G11 = m1*l1*g*cos(x(1)) + m2*g*(l2*cos(x(1)+ x(2))+l1*cos(x(1)));
    G12 = m2*g*l2*cos(x(1)+x(2));
    G = [G11;G12];


    rhs(1) = x(3);
    rhs(2) = x(4);
    % F = kp*e + ki*[x(5);x(6)] + kd*e_der;
    F = [kp1*e(1);kp2*e(2)] + [ki1*x(5); ki2*x(6)] + [kd1*e_der(1); kd2*e_der(2)];
    rhs(3:4) = (-1*M*C*(x(3:4)) + M*G + F)';
    rhs(5) = e(1);
    rhs(6) = e(2);
end
