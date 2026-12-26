function [xCoopL, xCoopR] = CoordinationPolicy(xDes, xL, xR, HL, HR)
    mu0 = 0.01;
    muL = mu0 + norm(xDes - xL);
    muR = mu0 + norm(xDes - xR);
    xHat = (muL*xL + muR*xR) / (muL + muR);
    
    C   = [HL, -HR];
    HLR = [   HL     , zeros(6,6); 
           zeros(6,6),     HR   ];
    x   = HLR * (eye(12) - pinv(C)*C) * [xHat; xHat];
    xCoopL = x(1:6);
    xCoopR = x(7:12);
end