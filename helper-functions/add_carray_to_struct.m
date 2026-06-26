function params = add_carray_to_struct(params,cells,num_array)

    for k = 1:numel(cells)
        fname = char(cells{k});
        params.(fname) = num_array(k);
    end

end