function plot_report(logs,p,globalPath)
% Export six standalone, 300-dpi MATLAB figures analogous to ROS2 HMI.
% Existing simulation and A*/DWA/TEB algorithms are unchanged.
% All obstacle centers/radii come from the *shared* p.obstacles scenario.json.
if ~exist('results','dir'),mkdir('results');end
modes={'MATLAB DWA','MATLAB TEB'};
names={'01_quy_dao_vat_can','02_toc_do_tinh_tien','03_van_toc_vx_vy', ...
       '04_van_toc_goc','05_lenh_dieu_khien','06_mo_men_bon_banh'};
titleText={'Quy dao XY - A* / DWA / TEB / vat can', ...
 'Toc do tinh tien |v|','Van toc than vx, vy','Van toc goc wz', ...
 'Lenh dieu khien vx_ref, vy_ref','Mo-men 4 banh FL / FR / RL / RR'};
wheel={'FL','FR','RL','RR'};
for panel=1:6
    h=figure('Name',['OMNI4 ',titleText{panel}],'Color','w', ...
             'Visible','off','Position',[60 80 1000 680]);
    hold on;grid on;
    switch panel
        case 1
            plot(globalPath(:,1),globalPath(:,2),'k--', ...
                'LineWidth',1.4,'DisplayName','Duong A*');
            a=linspace(0,2*pi,180);
            for o=1:size(p.obstacles,1)
                cx=p.obstacles(o,1);cy=p.obstacles(o,2);r=p.obstacles(o,3);
                fill(cx+r*cos(a),cy+r*sin(a),[.94 .72 .59], ...
                    'EdgeColor',[.65 .25 .14],'FaceAlpha',.5,'HandleVisibility','off');
                inflated=r+p.radius+p.margin;
                plot(cx+inflated*cos(a),cy+inflated*sin(a),'--', ...
                    'Color',[.65 .25 .14],'HandleVisibility','off');
                plot(cx,cy,'+','Color',[.5 .18 .12], ...
                    'HandleVisibility','off');
                text(cx+.10,cy+.10,sprintf('O%d (%.2f, %.2f), r=%.2fm', ...
                    o,cx,cy,r),'FontSize',9);
            end
            for k=1:2
                log=logs{k};
                if ~isempty(log)
                    plot(log(:,2),log(:,3),'LineWidth',1.8, ...
                        'DisplayName',modes{k});
                end
            end
            plot(p.start(1),p.start(2),'g^','MarkerSize',8, ...
                'DisplayName','Xuat phat');
            plot(p.goal(1),p.goal(2),'r*','MarkerSize',10, ...
                'DisplayName','Dich');
            xlim(p.bounds(1:2));ylim(p.bounds(3:4));axis equal;
            xlabel('X [m]');ylabel('Y [m]');
        case 2
            for k=1:2
                log=logs{k};
                if isempty(log),continue;end
                plot(log(:,1),hypot(log(:,5),log(:,6)), ...
                    'LineWidth',1.5,'DisplayName',modes{k});
            end
            xlabel('Thoi gian [s]');ylabel('|v| [m/s]');
        case 3
            for k=1:2
                log=logs{k};if isempty(log),continue;end
                plot(log(:,1),log(:,5),'LineWidth',1.5, ...
                    'DisplayName',[modes{k},' vx']);
                plot(log(:,1),log(:,6),'--','LineWidth',1.5, ...
                    'DisplayName',[modes{k},' vy']);
            end
            xlabel('Thoi gian [s]');ylabel('Van toc [m/s]');
        case 4
            for k=1:2
                log=logs{k};if isempty(log),continue;end
                plot(log(:,1),log(:,7),'LineWidth',1.5, ...
                    'DisplayName',[modes{k},' wz']);
                plot(log(:,1),log(:,10),'--','LineWidth',1.2, ...
                    'DisplayName',[modes{k},' wz_ref']);
            end
            xlabel('Thoi gian [s]');ylabel('Van toc goc [rad/s]');
        case 5
            for k=1:2
                log=logs{k};if isempty(log),continue;end
                plot(log(:,1),log(:,8),'LineWidth',1.5, ...
                    'DisplayName',[modes{k},' vx_ref']);
                plot(log(:,1),log(:,9),'--','LineWidth',1.5, ...
                    'DisplayName',[modes{k},' vy_ref']);
            end
            xlabel('Thoi gian [s]');ylabel('Lenh van toc [m/s]');
        case 6
            for k=1:2
                log=logs{k};if isempty(log),continue;end
                for j=1:4
                    plot(log(:,1),log(:,10+j),'LineWidth',1.2, ...
                         'DisplayName',[modes{k},' ',wheel{j}]);
                end
            end
            xlabel('Thoi gian [s]');ylabel('Mo-men banh [Nm]');
    end
    title(titleText{panel},'Interpreter','none');
    legend('Location','best');
    set(gca,'FontName','Times New Roman','FontSize',12);
    print(h,fullfile('results',['omni4_matlab_',names{panel},'.png']), ...
          '-dpng','-r300');
    close(h);
end
fprintf('Exported six 300-DPI MATLAB plots to matlab/results/\n');
end
