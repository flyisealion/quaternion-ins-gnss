function verify_default_en()
% Exercise the normal Run callbacks and compare with the reference trajectory.
m='INS_GNSS_ThesisLab_EN';
load_system(m);
here=fileparts(mfilename('fullpath'));
dest=fullfile(here,'results','gyro_settings');
if ~isfolder(dest),mkdir(dest);end
print(['-s' m],fullfile(dest,'model.png'),'-dpng','-r165');
cfg=thesisen.Experiment.read(m);
assert(cfg.sensorModel==2 && cfg.estimateGyroBias && cfg.seed==2007 && cfg.duration==600);
sim(m);
r=evalin('base','thesisResultEN');
assert(numel(r.nis)==600 && numel(r.time)==60001 && isequaln(cfg,r.config));
expected=[5.25857097554142 4.59062856172096 .450148853811343 .229197268397231 .3276921276533 3.78991917475727];
err=max(abs(r.metrics{'INS_GPS',:}-expected));
assert(err<1e-7);
f=findall(groot,'Type','figure','Name','ThesisLab EN | Filter diagnostics');
assert(isscalar(f));
exportgraphics(f,fullfile(dest,'diagnostics.png'),'Resolution',158);
fprintf('PASS: 600 s with normal callbacks. Largest absolute RMSE difference %.16g.\n',err)
end
