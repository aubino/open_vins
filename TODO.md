### What to do to improve current version of openvins 
- Extend ov_core for external tracking 
- Add Gpu tracker that are optimised ( FAST + KLT tracker and Orb/Surf/Any Detector that is robust but not fast)
- Fully use dynamic initialisation to get clones when we have initialized 
- Partially reset state Covarance when it's too much or too little
- Improve msckf point selection by not waiting for them to reach minimum clones length befor taking them into account
- Improve General points selection by Taking in account distance between points before selection , and if slam points are already selected, maximize distance between points during selections. 
- Solve bug https://github.com/rpng/open_vins/issues/415 of the dynamic initializer