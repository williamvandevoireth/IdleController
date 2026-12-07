function Rf = fa_(c,O)
tmp = [tempname '.mat']; save(tmp,'-struct','c'); evalc('Rf = freq_analysis(tmp,plots="none");'); delete(tmp);
end
