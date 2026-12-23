for S in base mx sh
do F=out/failed_$S 
rm -rf $F 
mkdir -p $F 
grep ' FAIL' out/summary_$S.txt > $F/failed.txt 
awk '{print $1}' $F/failed.txt | while read n 
do mkdir -p $F/$n 
find out/cells_${S}_$n \( -name '*.log' -o -name '*.txt' \) -exec cp {} $F/$n/ \; 

done 
echo "$(wc -l < $F/failed.txt) failed -> $F"
done