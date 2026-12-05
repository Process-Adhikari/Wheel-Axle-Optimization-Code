%This code is meant to give proper dimensional analysis of a bearing
%system to find the most optimal design.
%Units are in ft/in/ksi | Mohr Circle is in psi
%User: Process Adhikari
close all
clc
clear
results = [];
row = 1;
totalamount = 0;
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
%PrincipleStress
sigma1 = (sigma_bending/2) + sqrt((sigma_bending/2)^2+torquetorsion^2);
sigma2 = (sigma_bending/2) - sqrt((sigma_bending/2)^2+torquetorsion^2);
sigmavm = sqrt(sigma_bending^2 + 3*(torquetorsion^2));
sigmavm = sigmavm/1000;
%Reactionary Force Test
works = 1;
totalamount = totalamount + 1;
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
results(row,:) = [MaterialType,do,di,bearingweight,AngleofTwistdeg,VerticalDeflection,costtotal,works,StressMargin,sigma_bending,torquetorsion,sigmavm];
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
%Normalize all the data from a ratio of 0-1 (0 is optimal | 1 is
%nonoptimal
normBearingWeight = ((results(:,4)) - min(results(:,4))) / (max(results(:,4)) - min(results(:,4)));
normVerticalDeflection = ((results(:,6)) - min(results(:,6))) / (max(results(:,6)) - min(results(:,6)));
normVerticalCost = ((results(:,7)) - min(results(:,7))) / (max(results(:,7)) - min(results(:,7)));
normVerticalTwistAngle = ((results(:,5)) - min(results(:,5))) / (max(results(:,5)) - min(results(:,5)));
normStressMargin = (-(results(:,9)) + max(results(:,9))) / (max(results(:,9)) - min(results(:,9)));

%Find the lowest value of both combined to find the optimal balanced design
[~, DesignNoBalanced] = min(sqrt(normBearingWeight.^2 + normVerticalDeflection.^2));

fprintf("Amount of test's simulated: %d \n", totalamount)
fprintf("Amount of test's passed: %d \n\n", iterationsdone)


fprintf("Forces | Left Wheel: %.1f lbf, | Right Wheel: %.1f lbf | Max Bending Moment: %.1f lbf-in | Torque %.2f lbf-in \n\n", WheelleftForce, WheelrightForce,MomentMax, T_axle);


fprintf("Design A (Lightest - Row %d) | Material = %s | OD = %.2f | ID = %.2f | Weight = %.2f | Twist = %.2f | Deflection = %.4f | Estimate Cost = $%.2f (Actual: 190$)\n", ...
    DesignNoLW,MaterialNames(results(DesignNoLW,1)), results(DesignNoLW, 2:7));
fprintf("Design B (Stiffest - Row %d) | Material = %s | OD = %.2f | ID = %.2f | Weight = %.2f | Twist = %.2f | Deflection = %.4f | Cost = $%.2f (Actual: 202.69$)\n", ...
    DesignNoStiff, MaterialNames(results(DesignNoStiff,1)), results(DesignNoStiff, 2:7));
fprintf("Design C (Balanced - Row %d) | Material = %s | OD = %.2f | ID = %.2f | Weight = %.2f | Twist = %.2f | Deflection = %.4f | Cost = $%.2f (Actual: 181.99$)\n\n", ...
    DesignNoBalanced,MaterialNames(results(DesignNoBalanced,1)),results(DesignNoBalanced, 2:7));


%Matrix based on if cases. the more they pass the less the number gets
normMatrix = [normBearingWeight, normVerticalDeflection, normVerticalCost, normVerticalTwistAngle, normStressMargin];
Matrixscores = 5 - (normMatrix >  0.2) - (normMatrix > 0.4) - (normMatrix  > 0.6) - (normMatrix > 0.8);

scoreDesignStiff = Matrixscores(DesignNoStiff, :);
scoreDesignLW = Matrixscores(DesignNoLW, :);
scoreDesignBalanced = Matrixscores(DesignNoBalanced, :);

%Weights for the matrix
DesignMatrixWeights = [0.3,0.2,0.2,0.2,0.1];
DesignMatrix = [scoreDesignLW; scoreDesignStiff;scoreDesignBalanced] .* DesignMatrixWeights;

%Their total scores printed out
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

%Mohr circle
designIndices = [DesignNoLW, DesignNoStiff, DesignNoBalanced];
designLabels = ["Design A (Lightest)", "Design B(Stiffest)", "Design C(Balanced)"];
theta_circle = linspace(0,2*pi,360);

figure('Name', "Mohr Circle for the 3 desgins", 'Position', [100,100,1300,420]);


%Mohr circle for each design loop
for i = 1:3

    %Getting the variables I didn't save since that would hog the results
    %list
    idx = designIndices(i);
    matName = MaterialNames(results(idx,1));
    do_design = results(idx,2);
    di_design = results(idx,3);
    
    J_val = (pi/32) * (do_design^4 - di_design^4);
    I_val = J_val/2;
    
    %sigma_y is 0 here since we don't have a transverse stress
    sigma_x = results(idx,10);
    sigma_y = 0;
    tau_xy = results(idx,11);

    sigma_avg = (sigma_x) / 2;
    tau_avg = (tau_xy) / 2;

    R = sqrt(((sigma_x - sigma_y)/2)^2 + tau_xy^2);
    sigma_1 = sigma_avg + R;
    sigma_2 = sigma_avg - R;
    tau_max = R;

    fprintf("%s (%s, OD =%.2f in, ID=%.2f in): sigma_max = %.2f psi | sigma_1 = %.2f psi | sigma_2 = %.2f psi | tau_max = %.1f psi | sigmavm = %.3f psi | Margin = %.2f\n", designLabels(i), matName, do_design,di_design,sigma_x, sigma_1,sigma_2,tau_max, results(idx,12), results(idx,9));
    
    %Plot for the Mohr circle 
    subplot(1,3,i);
    plot(sigma_avg + R*cos(theta_circle), R*sin(theta_circle), 'b-', 'LineWidth', 2);
    hold on;

    %Main Mohr circle
    plot([sigma_x, sigma_y], [tau_xy, -tau_xy], 'ro-', 'LineWidth', 1.5,'MarkerFaceColor','r');
    
    %Diameter line
    plot([sigma_1,sigma_2], [0,0], 'ks', 'MarkerSize', 7, 'MarkerFaceColor', 'k');
    
    %Principal stress's
    plot(sigma_avg,0,'g+', 'MarkerSize',8,'LineWidth', 1.5);
    
    %Plotting the variables into the graph
    text(sigma_1, 0, sprintf(' \\sigma_1 = %.2f', sigma_1), 'VerticalAlignment', 'bottom','FontWeight','bold');
    text(sigma_2, 0, sprintf(' \\sigma_2 = %.2f', sigma_2), 'VerticalAlignment', 'top','FontWeight','bold');
    text(sigma_avg, tau_max, sprintf(' \\tau_{max} = %.2f', tau_max),'VerticalAlignment', 'middle','FontWeight','bold');
    text(sigma_avg, tau_max/2, sprintf(' R = %.2f psi', R), 'HorizontalAlignment', 'left','FontWeight','bold');
    text(sigma_avg, 0, sprintf('\\sigma_{avg} = %.2f', sigma_avg),'FontWeight', 'bold');

    yline(0,'k--')
    xline(0,'k--')
    axis equal;
    grid on;

    %Matlab dislikes numbers over 10000 and since we are in psi we will
    %make it not expand out to 10^4
    ax = gca;
    ax.XAxis.Exponent = 0;
    ax.YAxis.Exponent = 0;

    %Labeling the Axis
    xlabel('Normal Stress \sigma (psi)');
    ylabel('Shear Stress \tau (psi)');

    %Showing the title so you know which one is which
    title(sprintf('%s (%s)', designLabels(i), matName));

    %Expanding area to prevent overlapping
    margin = R * 1.75;
    xlim([sigma_avg-margin, sigma_avg+margin]);
    ylim([-margin,margin])
    
end

%Prints the best result
if sumDesignBEST == sumDesignLW
    fprintf ("The Best Design is the Lightweight Design [A]\n")
end

if sumDesignBEST == sumDesignStiff
    fprintf ("The Best Design is the Sturdy Design [B]\n")
end

if sumDesignBEST == sumDesignBalanced
    fprintf ("The Best Design is the Balanced Design [C]\n")
end

