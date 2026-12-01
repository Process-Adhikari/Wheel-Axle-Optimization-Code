%This code is meant to give proper dimentional analysis of a bearing system
%Input to adjust for testing
%Code Ettique
%Units are in ft/in/ksi
%Input
clc
clear
results = [];
row = 1;
iterationsdone = 0;
for do = 1:0.01:2
for di = 0.5:0.01:(do-0.01)
for MaterialType = 1:4
if MaterialType == 1
%6061-T6 Aluminum
E_ksi = 10 * 10^3;
G = 3.8 * 10^3;
Yield = 40;
density = 0.098;
cost = 3.57;
elseif MaterialType == 2
%1018 Steel
E_ksi = 29 * 10^3;
G = 11.2*10^3;
Yield = 54;
density = 0.284;
cost = 0.92;
elseif MaterialType == 3
%4140 Steel
E_ksi = 30 * 10^3;
G = 11.5 * 10^3;
Yield = 95;
density = 0.284;
cost = 3.06;
elseif MaterialType == 4
%7075-T6 Aluminum
E_ksi = 10.4 * 10^3;
G = 3.9 * 10^3;
Yield = 73;
density = 0.102;
cost = 10.31;
else
error("Please enter a number")
end
%Length and Force (Given)
ForceRearCart = 300*0.6/2; %lbf
totalLength = 48; %in
Lengthbearing1 = 10; %in
Lengthbearing2 = 38; %in
LengthCenter = 24; %in
PositionWheelLeft = 0; %in
PositionSprocket = 16; %in
%Tension Calculation
rpm = 3600;
Power = 10; %hp
T = ((Power * 5252) / rpm); %Engine Torque;
T_axle = T * 12*6; %in-lbs;
%J I and A calculation
J = (pi/32)*(do^4-di^4);
I = J/2;
A = (pi/4)*(do^2-di^2);
%Bearing Weight
bearingweight = A * totalLength * density;
%Torque calcuation
E_psi = E_ksi * 1000;
G_psi = G * 1000;
torquetorsion = T_axle*(do/2)/J;
%Angle of Twist Calculation
AngleofTwistrad= (T_axle*(totalLength-PositionSprocket))/(J*G_psi);
AngleofTwistdeg= AngleofTwistrad*(180/pi);
%Vertical Deflection Calculation
%Logic: Fy forces are Force of the cart + force of the cart = the sum of
%the Load and for moments its force of the cart * distance from point of
%refrence * distance. With this use [1 1] at the top will be a reactionary
%force and we can solve for the Rear cart of one of them. For the other one
%we know that we need a point of refrence which means the Force of the cart
%for 1 will be = 0 in length and the other will be the total length. with
%this we can get both systems
A_mat = [1,1 ; 0, totalLength];
Vector = [ForceRearCart + ForceRearCart; (ForceRearCart*Lengthbearing1) + (ForceRearCart*Lengthbearing2)];
%With this we get R1 + R2 = ForceRearCart * 2 and R1*Length + R2*Length =
%Moment of forces
R = A_mat\Vector;
WheelleftForce = R(1);
WheelrightForce = R(2);
%Support Reactions
% Simply Supported, 2 Loads at Equal Distances from Supports https://mechanicalc.com/reference/beam-deflection-tables
VerticalDeflection = ForceRearCart*Lengthbearing1*((3*(totalLength^2))-(4*(Lengthbearing1^2)))/(24*E_psi*I);
L_span = Lengthbearing2-Lengthbearing1;
MomentMax = (ForceRearCart*Lengthbearing1);
%There is no axial stress since nothing is pushing or pulling from the x
%axis there is only bending in this system.
sigma_bending = MomentMax*(do/2)/I;
%PrincipleStress's
sigma1 = (sigma_bending/2) + sqrt((sigma_bending/2)^2+torquetorsion^2);
sigma2 = (sigma_bending/2) - sqrt((sigma_bending/2)^2+torquetorsion^2);
sigmavm = sqrt(sigma_bending^2 + 3*(torquetorsion^2));
sigmavm = sigmavm/1000;
%Reactionary Force Test
works = 1;
if bearingweight >= 6
works = 0;
end
if AngleofTwistdeg > 2.0
works = 0;
end
if VerticalDeflection > 0.1
works = 0;
end
if sigmavm > Yield
   works = 0;
end
if works == 1
StressMargin = (Yield/sigmavm) -1;
costtotal = cost * bearingweight;
results(row,:) = [MaterialType,do,di,bearingweight,AngleofTwistdeg,VerticalDeflection,costtotal,works,StressMargin];
row = row + 1;
iterationsdone = iterationsdone +1;
%Save the working components
end
end
end
end

MaterialNames = ["6061-T6 Aluminum", "1018 Steel", "4140 Steel", "7075-T6 Aluminum"];

%Design A
[minDeflection,DesignNoStiff] = min(results(:,6));

%Design B
[lightweightDesign,DesignNoLW] = min(results(:,4));

%Design C
%Normalize all the data from a ratio of 0-1 (0 is optiminal | 1 is
%nonoptiminal
normBearingWeight = ((results(:,4)) - min(results(:,4))) / (max(results(:,4)) - min(results(:,4)));
normVerticalDeflection = ((results(:,6)) - min(results(:,6))) / (max(results(:,6)) - min(results(:,6)));
normVerticalCost = ((results(:,7)) - min(results(:,7))) / (max(results(:,7)) - min(results(:,7)));
normVerticalTwistAngle = ((results(:,5)) - min(results(:,5))) / (max(results(:,5)) - min(results(:,5)));
normStressMargin = (-(results(:,9)) + max(results(:,9))) / (max(results(:,9)) - min(results(:,9)));

%Find the lowest value of both combined to find the balanced design
[~, DesignNoBalanced] = min(sqrt(normBearingWeight.^2 + normVerticalDeflection.^2));

fprintf("Amount of test's passed: %d \n\n", iterationsdone)
fprintf("Design A (Lightest - Row %d) | Material = %s | OD = %.2f | ID = %.2f | Weight = %.2f | Twist = %.2f | Deflection = %.4f | Cost = $%.2f \n", ...
    DesignNoLW,MaterialNames(results(DesignNoLW,1)), results(DesignNoLW, 2:7));
fprintf("Design B (Stiffest - Row %d) | Material = %s | OD = %.2f | ID = %.2f | Weight = %.2f | Twist = %.2f | Deflection = %.4f | Cost = $%.2f \n", ...
    DesignNoStiff, MaterialNames(results(DesignNoStiff,1)), results(DesignNoStiff, 2:7));
fprintf("Design C (Balanced - Row %d) | Material = %s | OD = %.2f | ID = %.2f | Weight = %.2f | Twist = %.2f | Deflection = %.4f | Cost = $%.2f \n\n", ...
    DesignNoBalanced,MaterialNames(results(DesignNoBalanced,1)),results(DesignNoBalanced, 2:7));

normMatrix = [normBearingWeight, normVerticalDeflection, normVerticalCost, normVerticalTwistAngle, normStressMargin];
Matrixscores = 5 - (normMatrix >  0.2) - (normMatrix > 0.4) - (normMatrix  > 0.6) - (normMatrix >= 0.8);

scoreDesignStiff = Matrixscores(DesignNoStiff, :);
scoreDesignLW = Matrixscores(DesignNoLW, :);
scoreDesignBalanced = Matrixscores(DesignNoBalanced, :);

DesignMatrixWeights = [0.3,0.2,0.2,0.2,0.1];
DesignMatrix = [scoreDesignStiff; scoreDesignLW; scoreDesignBalanced] .* DesignMatrixWeights;

sumDesignStiff = sum(scoreDesignStiff .* DesignMatrixWeights);
sumDesignLW = sum(scoreDesignLW .* DesignMatrixWeights);
sumDesignBalanced = sum(scoreDesignBalanced .* DesignMatrixWeights);
fprintf("Design A Ratings | BearingWeight: %d | VerticalDeflection: %d | Cost: %d | TwistAngle: %d | StressMargin: %d\n", scoreDesignLW);
fprintf("Design B Ratings | BearingWeight: %d | VerticalDeflection: %d | Cost: %d | TwistAngle: %d | StressMargin: %d\n", scoreDesignStiff);
fprintf("Design C Ratings | BearingWeight: %d | VerticalDeflection: %d | Cost: %d | TwistAngle: %d | StressMargin: %d\n\n", scoreDesignBalanced);
fprintf("Design A Total score: %.2f \n",sumDesignLW);
fprintf("Design B Total score: %.2f \n",sumDesignStiff);
fprintf("Design C Total score: %.2f \n\n",sumDesignBalanced);

sumDesignBEST = max([sumDesignBalanced,sumDesignLW,sumDesignStiff]);

if sumDesignBEST == sumDesignLW;
fprintf ("The Best Design is the Lightweight Design [A]")
end

if sumDesignBEST == sumDesignStiff;
    fprintf ("The Best Design is the Sturdy Design [B]")
end

if sumDesignBEST == sumDesignBalanced;
    fprintf ("The Best Design is the Balanced Design [C]")
end

