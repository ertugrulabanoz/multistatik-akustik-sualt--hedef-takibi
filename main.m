% -------------------------------------------------------------------------
% Multistatik Akustik Sualtı Hedef Takibi (EKF ile)
% Açıklama: Bir helikopter (kaynak) ve üç sonoboy (alıcı) kullanarak
%           doğrusal ve sabit hızla hareket eden bir denizaltının konumunu
%           takip etme simülasyonu.
% -------------------------------------------------------------------------

function main
    %% 1. AYARLAR VE SİSTEM TANIMLARI
    cfg.T = 20;  % Örnekleme periyodu (s)
    cfg.c = 1500;  % Ses hızı (m/s)
    cfg.sure = 600;  % Toplam süre (s)
    cfg.adim = cfg.sure / cfg.T;
    
    % Gürültü Parametreleri
    cfg.sigma_olcum = 0.01;  % Ölçüm hatası standart sapması (saniye)
    cfg.sigma_surec = 0.1;  % Süreç gürültüsü (sistem belirsizliği)

    % Geometri
    cfg.pos_helikopter = [0; 0];
    cfg.pos_sonoboylar = [ 5000, 10000; 
                          -5000, 10000; 
                              0, 15000 ]';  % 2x3 Matris

    %% 2. SENARYO A: TEKİL ÇALIŞTIRMA (Görsel Kontrol İçin)
    fprintf('--- Senaryo A: Tekil Simülasyon Çalıştırılıyor ---\n');
    
    % Gerçek Yörüngeyi (Ground Truth) Üret
    x_baslangic = [-2000; 2000; 10; 5];  % [x, y, vx, vy]
    [x_gercek] = f_yorunge_uret(cfg, x_baslangic);
    
    % Ölçümleri Simüle Et
    [z_olcumler] = f_olcum_sim(cfg, x_gercek);
    
    % EKF Algoritmasını Çalıştır 
    x_tahmin_ilk = [-1000; 1000; 0; 0];  % Başlangıç tahmini (biraz hatalı başlatıyoruz)
    P_ilk = eye(4) * 5000;
    
    [x_tahmin, ~] = f_ekf_takip(cfg, z_olcumler, x_tahmin_ilk, P_ilk);
    
    % Sonuçları Çizdir
    cizdir_sonuclar(cfg, x_gercek, x_tahmin, z_olcumler);

    %% 3. SENARYO B: PERFORMANS ANALİZİ (Monte Carlo) 
    fprintf('\n--- Senaryo B: Monte Carlo Performans Analizi ---\n');
    MC_sayisi = 100;  % Tekrar sayısı
    toplam_hata_kare = zeros(1, cfg.adim);
    
    tic;  % Süre tut
    for m = 1:MC_sayisi
        % Her döngüde farklı gürültü ile ölçüm üret
        [z_mc] = f_olcum_sim(cfg, x_gercek);
        
        % Filtreyi çalıştır
        [x_est_mc, ~] = f_ekf_takip(cfg, z_mc, x_tahmin_ilk, P_ilk);
        
        % Konum hatasını hesapla (Euclidean Distance)
        pos_err = sqrt(sum((x_gercek(1:2,:) - x_est_mc(1:2,:)).^2));
        toplam_hata_kare = toplam_hata_kare + pos_err.^2;
    end
    sure = toc;
    
    % RMSE Hesapla
    RMSE = sqrt(toplam_hata_kare / MC_sayisi);
    fprintf('%d Monte Carlo döngüsü %.2f saniyede tamamlandı.\n', MC_sayisi, sure);
    fprintf('Son Adım RMSE: %.2f metre\n', RMSE(end));

    % Performans Grafiği
    figure;
    plot((0:cfg.adim-1)*cfg.T, RMSE, 'r-', 'LineWidth', 2);
    title(['Monte Carlo Analizi (N=', num2str(MC_sayisi), ') - RMSE']);
    xlabel('Zaman (s)'); ylabel('RMS Konum Hatası (m)');
    grid on;
end

%% ========================================================================
%  YARDIMCI FONKSİYONLAR (MODÜLLER)
%  ========================================================================

%% MODÜL 1: Gerçek Yörünge (Ground Truth) Üretici
function [x_gercek] = f_yorunge_uret(cfg, x_ilk)
    F = [1 0 cfg.T 0; 0 1 0 cfg.T; 0 0 1 0; 0 0 0 1];  % Durum Geçiş Matrisi (State Transition Matrix)
    
    x_gercek = zeros(4, cfg.adim);
    x_gercek(:,1) = x_ilk;
    
    for k = 1:cfg.adim-1
        w_k = cfg.sigma_surec * randn(4, 1);  % Süreç gürültüsü (Process Noise)
        x_gercek(:, k+1) = F * x_gercek(:, k) + w_k;
    end
end

%% MODÜL 2: Ölçüm Simülatörü
function [z_olcumler] = f_olcum_sim(cfg, x_gercek)
    num_sonoboy = size(cfg.pos_sonoboylar, 2);
    z_olcumler = zeros(num_sonoboy, cfg.adim);
    
    % Doğrudan Yol (Direct Path) Mesafeleri (Helikopter -> Sonoboy)
    d_direkt = zeros(num_sonoboy, 1);
    for i = 1:num_sonoboy
        d_direkt(i) = norm(cfg.pos_sonoboylar(:,i) - cfg.pos_helikopter);
    end
    
    for k = 1:cfg.adim
        pos_t = x_gercek(1:2, k);  % Hedefin k anındaki konumu
        
        for i = 1:num_sonoboy
            % Helikopter -> Hedef (Target)
            d_HT = norm(pos_t - cfg.pos_helikopter);

            % Hedef (Target) -> Sonoboy
            d_TS = norm(cfg.pos_sonoboylar(:,i) - pos_t);
            
            % Varış Zamanı Farkı (TDOA) Hesabı: (d_HT + d_TS - d_HS) / c
            dt_clean = (d_HT + d_TS - d_direkt(i)) / cfg.c;
            
            % Gürültü Ekle
            z_olcumler(i, k) = dt_clean + cfg.sigma_olcum * randn;
        end
    end
end

%% MODÜL 3: EKF Takip Algoritması 
function [x_tahmin, P_hist] = f_ekf_takip(cfg, z_olcum, x_ilk, P_ilk)
    num_sonoboy = size(cfg.pos_sonoboylar, 2);
    x_tahmin = zeros(4, cfg.adim);
    x_tahmin(:,1) = x_ilk;
    
    P = P_ilk;
    P_hist = zeros(4, 4, cfg.adim);
    P_hist(:,:,1) = P;
    
    % Durum Geçiş Matrisi (State Transition Matrix)
    F = [1 0 cfg.T 0; 0 1 0 cfg.T; 0 0 1 0; 0 0 0 1];
    
    % Süreç Gürültü Kovaryansı (Q) - Discrete White Noise Acceleration
    G = [cfg.T^2/2 0; 0 cfg.T^2/2; cfg.T 0; 0 cfg.T];
    Q = G * (cfg.sigma_surec^2) * G'; 
    
    % Ölçüm Gürültü Kovaryansı (R)
    R = eye(num_sonoboy) * (cfg.sigma_olcum^2);
    
    % Doğrudan Yol (Direct Path) Mesafeleri (Helikopter -> Sonoboy)
    d_direkt = zeros(num_sonoboy, 1);
    for i = 1:num_sonoboy
        d_direkt(i) = norm(cfg.pos_sonoboylar(:,i) - cfg.pos_helikopter);
    end
    
    % --- EKF DÖNGÜSÜ ---
    for k = 1:cfg.adim-1
        % 1. Tahmin (Prediction)
        x_on = F * x_tahmin(:, k);
        P_on = F * P * F' + Q;
        
        % 2. Jacobian ve Beklenen Ölçüm (Linearization)
        H = zeros(num_sonoboy, 4);
        h_beklenen = zeros(num_sonoboy, 1);
        pos_p = x_on(1:2);
        
        for i = 1:num_sonoboy
            R_h = norm(pos_p - cfg.pos_helikopter);
            R_s = norm(pos_p - cfg.pos_sonoboylar(:,i));
            
            % h(x) fonksiyonu
            h_beklenen(i) = (R_h + R_s - d_direkt(i)) / cfg.c;
            
            % Türevler (Chain Rule)
            H(i, 1) = (1/cfg.c) * ((pos_p(1)-cfg.pos_helikopter(1))/R_h + (pos_p(1)-cfg.pos_sonoboylar(1,i))/R_s);
            H(i, 2) = (1/cfg.c) * ((pos_p(2)-cfg.pos_helikopter(2))/R_h + (pos_p(2)-cfg.pos_sonoboylar(2,i))/R_s);
        end
        
        % 3. Güncelleme (Update)
        inovasyon = z_olcum(:, k+1) - h_beklenen;
        S = H * P_on * H' + R;
        K = P_on * H' / S;
        
        x_tahmin(:, k+1) = x_on + K * inovasyon;
        P = (eye(4) - K * H) * P_on;
        
        P_hist(:,:,k+1) = P;
    end
end

%% MODÜL 4: Görselleştirme
function cizdir_sonuclar(cfg, x_gercek, x_tahmin, ~)
    t = (0:cfg.adim-1)*cfg.T;
    
    % Yörünge Grafiği
    figure;
    plot(cfg.pos_helikopter(1), cfg.pos_helikopter(2), 'kp', 'MarkerSize', 10, 'MarkerFaceColor', 'k'); hold on;
    plot(cfg.pos_sonoboylar(1,:), cfg.pos_sonoboylar(2,:), 'bs', 'MarkerFaceColor', 'b');
    plot(x_gercek(1,:), x_gercek(2,:), 'g.-');
    plot(x_tahmin(1,:), x_tahmin(2,:), 'r.--');
    legend('Helikopter', 'Sonoboylar', 'Gerçek', 'Tahmin');
    xlabel('X (m)'); ylabel('Y (m)'); grid on; axis equal;
    title('Senaryo A: Yörünge Takibi');
    
    % Hata Grafiği (Tekil)
    err = sqrt(sum((x_gercek(1:2,:) - x_tahmin(1:2,:)).^2));
    figure;
    plot(t, err, 'k-');
    xlabel('Zaman (s)'); ylabel('Hata (m)'); grid on;
    title('Senaryo A: Anlık Konum Hatası');
end