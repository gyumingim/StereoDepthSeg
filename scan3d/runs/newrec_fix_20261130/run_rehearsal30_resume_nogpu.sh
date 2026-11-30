D=~/scanner/StereoDepthSeg-gsmap/scan3d/runs/newrec_fix_20261130
REC=~/scanner/StereoDepthSeg-gsmap/scan3d/runs/dryrun30_121801_20261127/rec_hs_20261112_121801_std30
bash -n ~/scanner/StereoDepthSeg-gsmap/scan3d/gsmap/newrec/newrec.sh || exit 9
cp /mnt/c/Users/a3162/AppData/Local/Temp/claude/b2ff6dea35ed22b8/31001698-6223-4dd7-82f9-f55fa47c7773/scratchpad/nr/run2.sh $D/run_rehearsal30_resume_nogpu.sh
find $D/rehearsal30 -name "*.part"
NEWREC_NO_GPU=1 NEWREC_NICE=10 bash ~/scanner/StereoDepthSeg-gsmap/scan3d/gsmap/newrec/newrec.sh $REC $D/rehearsal30 --ffs-kf 20 --stop-after export --steps 3000 --name rehearsal30_121801_ffs20 > $D/rehearsal30_resume.out 2>&1
echo "RC $?"; cat $D/rehearsal30_resume.out | cut -c1-200
