
echo u should have 
echo - two sets of xml definitions in folders message_definitions/v1.0/  AND ./message_definitions2/v1.0 to run this tool properly they can be symlinks 
echo - have installed the modified ./tools/mavgen.py into path as 'mavgen.py'
echo - have installed ./generator/mavgen.py as part of the packe into the usual location - dont run from sources
echo  pip install . from this folder?

mkdir tmp ; mkdir tmp2; 
 mavgen.py -o tmp -o2 tmp2 --lang xmldiff --wire-protocol=2.0 --definitions2=message_definitions2/v1.0/all.xml  message_definitions/v1.0/all.xml 
