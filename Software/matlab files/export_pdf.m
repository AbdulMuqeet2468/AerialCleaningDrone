N=360; A=0.24; C=@(s)100*(N-s)/N;
yw=[0 .1 .2 .3 .4 .5]; s1=[10 4 14 60 142 334];
ang=-60:10:60;
sth=[30 14 4 6 18 36 60 70 78 92 92 96 94];
sph=[73 67 57 51 53 60 60 60 53 51 57 67 73];
sps=[91 84 76 67 61 63 60 63 61 67 76 84 91];

figure; yyaxis left; plot(yw,C(s1),'-o'); ylabel('Coverage C (%)'); ylim([0 100]);
yyaxis right; ylim([0 100]*A/100); ylabel('Covered area (m^2)');
xline(0.3,'--'); xlabel('Wall distance y_w (m)'); grid on;
exportgraphics(gcf,'exp1_distance.pdf');

figure; yyaxis left; hold on;
plot(ang,C(sth),'-o',ang,C(sph),'-s',ang,C(sps),'-^');
ylabel('Coverage C (%)'); ylim([70 100]);
yyaxis right; ylim([70 100]*A/100); ylabel('Covered area (m^2)');
legend('\theta (X)','\phi (Y)','\psi (Z)'); xlabel('Wall angle (deg)'); grid on;
exportgraphics(gcf,'exp2_angles.pdf');